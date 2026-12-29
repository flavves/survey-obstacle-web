/* Interactive Map UI & Controller for Survey Obstacle Planner */
(function () {
  'use strict';

  const P = window.SurveyObstaclePlanner;
  const L = window.L;

  // =========================================================================
  // Internationalization (Standard JSON Locales: EN / TR / ES / FR / AZ / DE)
  // =========================================================================

  const ASSET_BASE = (document.documentElement && document.documentElement.dataset && document.documentElement.dataset.assetBase) || '';
  const PAGE_LANG = (document.documentElement && document.documentElement.dataset && document.documentElement.dataset.pageLang) || '';
  const LOCALE_BUNDLE = window.SurveyLocales || { languages: [], locales: {} };
  const SUPPORTED_LANGUAGES =
    LOCALE_BUNDLE.languages && LOCALE_BUNDLE.languages.length > 0
      ? LOCALE_BUNDLE.languages
      : [{ code: 'en', short: 'EN', name: 'English', nativeName: 'English', bcp47: 'en-US' }];
  const SUPPORTED_CODES = new Set(SUPPORTED_LANGUAGES.map((l) => l.code));

  function interp(template, vars) {
    return String(template || '').replace(/\{([a-zA-Z0-9_]+)\}/g, (_, k) =>
      vars && vars[k] !== undefined && vars[k] !== null ? String(vars[k]) : `{${k}}`
    );
  }

  const FALLBACK_LOCALE_PACK =
    (LOCALE_BUNDLE.locales && LOCALE_BUNDLE.locales.en) ||
    (LOCALE_BUNDLE.locales && Object.values(LOCALE_BUNDLE.locales)[0]) ||
    {};
  const RAW_EN_UI = FALLBACK_LOCALE_PACK.ui || {};
  const compiledUiCache = new Map();

  function compileUiLocale(rawUi) {
    const merged = {
      ...RAW_EN_UI,
      ...(rawUi || {}),
      presetNames: {
        ...(RAW_EN_UI.presetNames || {}),
        ...((rawUi && rawUi.presetNames) || {}),
      },
    };
    const s = (k) => (typeof merged[k] === 'string' ? merged[k] : RAW_EN_UI[k] || '');
    return {
      ...merged,
      obstacleDragTooltip: (name) => interp(s('obstacleDragTooltip'), { name }),
      polyMoveHandleTooltip: (name) => interp(s('polyMoveHandleTooltip'), { name }),
      cornerTitle: (n) => interp(s('cornerTitle'), { n }),
      cornerStartStatus: (n) => interp(s('cornerStartStatus'), { n }),
      cornerTooltip: (n, offset, isStart) => {
        const off = Math.abs(offset) > 1e-6 ? ` (${offset > 0 ? '+' : ''}${offset.toFixed(1)} m)` : '';
        const startTag = isStart ? s('cornerStartTag') : '';
        return interp(s('cornerTooltip'), { n, offset: off, startTag });
      },
      annCornerSelected: (n) => interp(s('annCornerSelected'), { n }),
      autoOptStatusSaved: (angle, dist, saved) => interp(s('autoOptStatusSaved'), { angle, dist, saved }),
      autoOptStatusOptimal: (angle, dist) => interp(s('autoOptStatusOptimal'), { angle, dist }),
      annAutoOptApplied: (angle, dist) => interp(s('annAutoOptApplied'), { angle, dist }),
      drawSurveyProgress: (n) => interp(s('drawSurveyProgress'), { n }),
      drawObsProgress: (n) => interp(s('drawObsProgress'), { n }),
      drawCircleProgress: (r) => interp(s('drawCircleProgress'), { r }),
      statCountsVal: (tCount, wCount) => interp(s('statCountsVal'), { t: tCount, w: wCount }),
      durationMinSec: (m, sec) => interp(s('durationMinSec'), { m, s: sec }),
      durationSec: (sec) => interp(s('durationSec'), { s: sec }),
      optSavings: (dist, pct) => interp(s('optSavings'), { dist, pct }),
      verticesCount: (n) => interp(s('verticesCount'), { n }),
      deleteObsAria: (name) => interp(s('deleteObsAria'), { name }),
      radiusAria: (name) => interp(s('radiusAria'), { name }),
      circleMoveTooltip: (name) => interp(s('circleMoveTooltip'), { name }),
      circleRadiusTooltip: (r) => interp(s('circleRadiusTooltip'), { r }),
      newPolyObstacle: (n) => interp(s('newPolyObstacle'), { n }),
      newCircleObstacle: (n) => interp(s('newCircleObstacle'), { n }),
      kmlObstacleName: (n) => interp(s('kmlObstacleName'), { n }),
      annSurveyCreated: (n) => interp(s('annSurveyCreated'), { n }),
      annCircleAdded: (r) => interp(s('annCircleAdded'), { r }),
      annObsDeleted: (name) => interp(s('annObsDeleted'), { name }),
      annKmlLoaded: (n) => interp(s('annKmlLoaded'), { n }),
      annDownloaded: (file) => interp(s('annDownloaded'), { file }),
      cameraReadout: (gsd, spacing, trigger) => interp(s('cameraReadout'), { gsd, spacing, trigger }),
      annCameraApplied: (spacing, trigger) => interp(s('annCameraApplied'), { spacing, trigger }),
      batterySummary: (count, usable) => interp(s('batterySummary'), { count, usable }),
      batterySingleNote: (time) => interp(s('batterySingleNote'), { time }),
      batteryChipLabel: (n, time) => interp(s('batteryChipLabel'), { n, time }),
      searchCoordsFound: (lat, lon) => interp(s('searchCoordsFound'), { lat, lon }),
      searchFoundCount: (n) => interp(s('searchFoundCount'), { n }),
      locateSuccess: (lat, lon) => interp(s('locateSuccess'), { lat, lon }),
    };
  }

  for (const [code, pack] of Object.entries(LOCALE_BUNDLE.locales || {})) {
    if (pack && pack.ui) {
      compiledUiCache.set(code, compileUiLocale(pack.ui));
    }
  }
  if (!compiledUiCache.has('en')) {
    compiledUiCache.set('en', compileUiLocale(RAW_EN_UI));
  }

  function normalizeLangCode(raw) {
    if (!raw) return null;
    const base = String(raw).trim().toLowerCase().split(/[-_]/)[0];
    return SUPPORTED_CODES.has(base) ? base : null;
  }

  function detectPathLang() {
    const declared = normalizeLangCode(PAGE_LANG);
    if (declared && declared !== 'en') return declared;
    try {
      const segs = window.location.pathname.split('/').filter(Boolean);
      for (let i = segs.length - 1; i >= 0; i--) {
        const candidate = normalizeLangCode(segs[i]);
        if (candidate && candidate !== 'en') return candidate;
      }
    } catch {
      // Ignore pathname errors
    }
    return null;
  }

  function detectInitialLang() {
    try {
      const queryLang = new URLSearchParams(window.location.search).get('lang');
      const fromQuery = normalizeLangCode(queryLang);
      if (fromQuery) return fromQuery;
    } catch {
      // Ignore URL errors
    }
    const fromPath = detectPathLang();
    if (fromPath) return fromPath;
    try {
      const saved = normalizeLangCode(localStorage.getItem('survey-obstacle-lang'));
      if (saved) return saved;
    } catch {
      // Ignore storage errors in restricted contexts
    }
    const candidates = Array.isArray(navigator.languages) && navigator.languages.length > 0
      ? navigator.languages
      : [navigator.language || 'en'];
    for (const nav of candidates) {
      const match = normalizeLangCode(nav);
      if (match) return match;
    }
    return 'en';
  }

  // =========================================================================
  // Application State
  // =========================================================================

  let recordProject = () => {};
  let nextObsId = 1;
  const state = {
    lang: detectInitialLang(),
    mode: 'select', // 'select' | 'survey' | 'obstacle-poly' | 'obstacle-circle' | 'home'
    surveyPolygon: [],
    vertexOffsets: [], // Per-vertex extra inset (+) or expand (-) in meters
    selectedVertexIndex: null,
    obstacles: [], // { id, type:'polygon'|'circle', name, presetKey?, vertices?, center?, radius?, inclusion:false }
    selectedObstacleId: null,
    homePosition: null,
    draftPoints: [],
    draftCircleCenter: null,
    draftCirclePreviewRadius: 0,
    lastResult: null,
    autoOptimize: {
      active: false,
      bestAngle: null,
      bestEntryPoint: null,
      bestDistance: null,
      improvementMeters: 0,
      evaluatedCount: 0,
    },
    camera: {
      preset: 'mavic3e',
      frontOverlap: 80,
      sideOverlap: 70,
      sensorWidthMm: 17.3,
      sensorHeightMm: 13.0,
      focalLengthMm: 12.29,
      imageWidthPx: 5280,
      imageHeightPx: 3956,
    },
    battery: {
      enabled: false,
      maxMinutes: 15,
      reservePercent: 20,
      selectedIndex: 0, // 0 = All batteries, 1..N = specific battery
      splitResult: null,
    },
    djiDrone: 'mavic3e',
    options: {
      gridAngle: 0,
      spacing: 15,
      clearance: 2.0,
      boundaryInset: 0,
      startVertexIndex: null,
      turnaroundDistance: 0,
      altitude: 30,
      entryPoint: 0,
      optimizeOrder: true,
      freeEndpoints: false,
      refly90Degrees: false,
      flyAlternateTransects: false,
      routeApproach: true,
      routeReturn: true,
      hoverAndCapture: false,
      triggerDistance: 15,
      speed: 6,
      showClearance: true,
      showWaypoints: true,
      additionalPolygons: [],
      clipToBoundary: false,
    },
  };

  function t() {
    return compiledUiCache.get(state.lang) || compiledUiCache.get('en');
  }

  function obstacleDisplayName(obs) {
    if (obs.presetKey && t().presetNames[obs.presetKey]) {
      return t().presetNames[obs.presetKey];
    }
    return obs.name;
  }

  // =========================================================================
  // Built-in Demo Presets
  // =========================================================================

  function buildPreset(name) {
    const names = t().presetNames;
    if (name === 'barrier') {
      const origin = { lat: 37.8746, lon: 32.4932 };
      const p0 = origin;
      const p1 = P.geoAtDistanceAndAzimuth(p0, 100, 90);
      const p2 = P.geoAtDistanceAndAzimuth(p1, 100, 180);
      const p3 = P.geoAtDistanceAndAzimuth(p2, 100, 270);
      const proj = P.makeLocalProjection(origin);
      const barrier = [
        [10, -60],
        [90, -60],
        [90, -40],
        [10, -40],
      ].map(([x, y]) => proj.toGeo({ x, y }));
      return {
        surveyPolygon: [p0, p1, p2, p3],
        obstacles: [{ id: nextObsId++, type: 'polygon', presetKey: 'barrier', name: names.barrier, vertices: barrier, inclusion: false }],
        homePosition: proj.toGeo({ x: -35, y: -50 }),
        options: { gridAngle: 0, spacing: 10, turnaroundDistance: 0, clearance: 2.0, entryPoint: 0, refly90Degrees: false },
      };
    }

    if (name === 'corridor') {
      const origin = { lat: 39.8915, lon: 32.7842 };
      const proj = P.makeLocalProjection(origin);
      const surveyPolygon = [
        [0, 0],
        [220, 15],
        [210, -155],
        [-10, -145],
      ].map(([x, y]) => proj.toGeo({ x, y }));
      const uObstacle = [
        [55, -35],
        [125, -35],
        [125, -110],
        [55, -110],
        [55, -92],
        [104, -92],
        [104, -53],
        [55, -53],
      ].map(([x, y]) => proj.toGeo({ x, y }));
      return {
        surveyPolygon,
        obstacles: [
          { id: nextObsId++, type: 'polygon', presetKey: 'uShape', name: names.uShape, vertices: uObstacle, inclusion: false },
          { id: nextObsId++, type: 'circle', presetKey: 'tower', name: names.tower, center: proj.toGeo({ x: 165, y: -78 }), radius: 18, inclusion: false },
        ],
        homePosition: proj.toGeo({ x: -38, y: -70 }),
        options: { gridAngle: 15, spacing: 16, turnaroundDistance: 6, clearance: 2.0, entryPoint: 0, refly90Degrees: false },
      };
    }

    const origin = { lat: 37.9512, lon: 32.5648 };
    const proj = P.makeLocalProjection(origin);
    const surveyPolygon = [
      [0, 0],
      [240, 22],
      [255, -150],
      [25, -175],
      [-18, -80],
    ].map(([x, y]) => proj.toGeo({ x, y }));
    const barn = [
      [62, -45],
      [118, -40],
      [114, -84],
      [58, -88],
    ].map(([x, y]) => proj.toGeo({ x, y }));
    return {
      surveyPolygon,
      obstacles: [
        { id: nextObsId++, type: 'polygon', presetKey: 'barn', name: names.barn, vertices: barn, inclusion: false },
        { id: nextObsId++, type: 'circle', presetKey: 'trees', name: names.trees, center: proj.toGeo({ x: 178, y: -96 }), radius: 22, inclusion: false },
      ],
      homePosition: proj.toGeo({ x: -45, y: -25 }),
      options: { gridAngle: 5, spacing: 18, turnaroundDistance: 5, clearance: 2.0, entryPoint: 0, refly90Degrees: false },
    };
  }

  // =========================================================================
  // Leaflet Map & Layer Setup
  // =========================================================================

  const map = L.map('map', {
    center: [37.9504, 32.5662],
    zoom: 17,
    maxZoom: 21,
    doubleClickZoom: false,
    zoomControl: true,
  });

  const baseLayers = {
    satellite: L.tileLayer(
      'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
      { maxZoom: 21, maxNativeZoom: 19, attribution: 'Esri World Imagery' }
    ),
    osm: L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
      maxZoom: 21,
      maxNativeZoom: 19,
      attribution: '&copy; OpenStreetMap',
    }),
    grid: L.layerGroup(),
  };
  let activeBasemap = 'satellite';
  baseLayers.satellite.addTo(map);

  const layers = {
    survey: L.layerGroup().addTo(map),
    clearance: L.layerGroup().addTo(map),
    obstacles: L.layerGroup().addTo(map),
    route: L.layerGroup().addTo(map),
    simTrail: L.layerGroup().addTo(map),
    waypoints: L.layerGroup().addTo(map),
    handles: L.layerGroup().addTo(map),
    simVehicle: L.layerGroup().addTo(map),
    draft: L.layerGroup().addTo(map),
    searchPin: L.layerGroup().addTo(map),
  };

  let obstacleDrag = null;

  const sim = {
    track: null,
    running: false,
    active: false,
    elapsedSec: 0,
    speedMultiplier: 5,
    followVehicle: false,
    rafId: null,
    lastFrameMs: 0,
  };

  // =========================================================================
  // DOM References
  // =========================================================================

  const el = {
    mapContainer: document.getElementById('map'),
    toolbar: document.getElementById('draw-toolbar'),
    toolButtons: Array.from(document.querySelectorAll('#draw-toolbar [data-mode]')),
    langSelect: document.getElementById('lang-select'),
    drawBanner: document.getElementById('draw-banner'),
    drawBannerText: document.getElementById('draw-banner-text'),
    btnDrawUndo: document.getElementById('btn-draw-undo'),
    btnDrawFinish: document.getElementById('btn-draw-finish'),
    btnDrawCancel: document.getElementById('btn-draw-cancel'),
    btnFit: document.getElementById('btn-fit'),
    btnClearAll: document.getElementById('btn-clear-all'),
    btnSearchToggle: document.getElementById('btn-search-toggle'),
    btnLocateMe: document.getElementById('btn-locate-me'),
    searchPopover: document.getElementById('search-popover'),
    searchForm: document.getElementById('map-search-form'),
    searchInput: document.getElementById('map-search-input'),
    btnSearchClose: document.getElementById('btn-search-close'),
    searchStatus: document.getElementById('search-status'),
    searchResults: document.getElementById('search-results'),
    selCameraPreset: document.getElementById('sel-camera-preset'),
    customCameraFields: document.getElementById('custom-camera-fields'),
    numCamSw: document.getElementById('num-cam-sw'),
    numCamSh: document.getElementById('num-cam-sh'),
    numCamFl: document.getElementById('num-cam-fl'),
    numCamIw: document.getElementById('num-cam-iw'),
    numFrontOverlap: document.getElementById('num-front-overlap'),
    numSideOverlap: document.getElementById('num-side-overlap'),
    cameraReadout: document.getElementById('camera-readout'),
    btnApplyCamera: document.getElementById('btn-apply-camera'),
    chkBatterySplit: document.getElementById('chk-battery-split'),
    numBatteryMin: document.getElementById('num-battery-min'),
    numBatteryReserve: document.getElementById('num-battery-reserve'),
    batterySummary: document.getElementById('battery-summary'),
    batteryChips: document.getElementById('battery-chips'),
    selDjiDrone: document.getElementById('sel-dji-drone'),
    btnExportKmz: document.getElementById('btn-export-kmz'),
    basemapBtns: Array.from(document.querySelectorAll('[data-basemap]')),
    presetBtns: Array.from(document.querySelectorAll('[data-preset]')),
    kmlImport: document.getElementById('kml-import'),
    errorBox: document.getElementById('obstacle-error'),
    statTotalDist: document.getElementById('stat-total-dist'),
    statSplitDist: document.getElementById('stat-split-dist'),
    statCounts: document.getElementById('stat-counts'),
    statAreaTime: document.getElementById('stat-area-time'),
    statOptBadge: document.getElementById('stat-opt-badge'),
    inputAngle: document.getElementById('input-angle'),
    numAngle: document.getElementById('num-angle'),
    inputSpacing: document.getElementById('input-spacing'),
    numSpacing: document.getElementById('num-spacing'),
    inputClearance: document.getElementById('input-clearance'),
    numClearance: document.getElementById('num-clearance'),
    inputBoundaryInset: document.getElementById('input-boundary-inset'),
    numBoundaryInset: document.getElementById('num-boundary-inset'),
    cornerBanner: document.getElementById('corner-banner'),
    cornerBannerTitle: document.getElementById('corner-banner-title'),
    cornerStartBadge: document.getElementById('corner-start-badge'),
    btnCornerToggleStart: document.getElementById('btn-corner-toggle-start'),
    btnCornerClose: document.getElementById('btn-corner-close'),
    inputCornerOffset: document.getElementById('input-corner-offset'),
    numCornerOffset: document.getElementById('num-corner-offset'),
    cornerDeltaBtns: Array.from(document.querySelectorAll('[data-corner-delta]')),
    cornerResetOneBtn: document.querySelector('[data-corner-reset="one"]'),
    btnCornersResetAll: document.getElementById('btn-corners-reset-all'),
    startCornerStatus: document.getElementById('start-corner-status'),
    startCornerStatusText: document.getElementById('start-corner-status-text'),
    btnClearStartCorner: document.getElementById('btn-clear-start-corner'),
    btnAutoOptimize: document.getElementById('btn-auto-optimize'),
    autoOptimizePill: document.getElementById('auto-optimize-pill'),
    autoOptimizeStatus: document.getElementById('auto-optimize-status'),
    inputTurnaround: document.getElementById('input-turnaround'),
    numTurnaround: document.getElementById('num-turnaround'),
    inputAltitude: document.getElementById('input-altitude'),
    numAltitude: document.getElementById('num-altitude'),
    quickAngleBtns: Array.from(document.querySelectorAll('[data-angle]')),
    entryBtns: Array.from(document.querySelectorAll('[data-entry]')),
    btnRotateEntry: document.getElementById('btn-rotate-entry'),
    chk2Opt: document.getElementById('chk-2opt'),
    chkFreeEnds: document.getElementById('chk-free-ends'),
    chkRefly: document.getElementById('chk-refly'),
    chkAlternate: document.getElementById('chk-alternate'),
    chkApproach: document.getElementById('chk-approach'),
    chkReturn: document.getElementById('chk-return'),
    chkHover: document.getElementById('chk-hover'),
    numTrigger: document.getElementById('num-trigger'),
    numSpeed: document.getElementById('num-speed'),
    chkShowClearance: document.getElementById('chk-show-clearance'),
    chkShowWp: document.getElementById('chk-show-wp'),
    obstacleCount: document.getElementById('obstacle-count'),
    obstacleList: document.getElementById('obstacle-list'),
    obstacleEmpty: document.getElementById('obstacle-empty'),
    inputMissionName: document.getElementById('input-mission-name'),
    btnExportKml: document.getElementById('btn-export-kml'),
    btnExportPlan: document.getElementById('btn-export-plan'),
    btnExportGeojson: document.getElementById('btn-export-geojson'),
    statusRegion: document.getElementById('status-region'),
    btnToggleSidebar: document.getElementById('btn-toggle-sidebar'),
    btnOpenGuide: document.getElementById('btn-open-guide'),
    guideDialog: document.getElementById('guide-dialog'),
    controlPanel: document.querySelector('.control-panel'),
    panelHeader: document.querySelector('.panel-header'),
    mapHudBottom: document.querySelector('.map-hud-bottom'),
    simDock: document.getElementById('sim-dock'),
    btnSimPlay: document.getElementById('btn-sim-play'),
    iconSimPlay: document.getElementById('icon-sim-play'),
    iconSimPause: document.getElementById('icon-sim-pause'),
    simPlayLabel: document.getElementById('sim-play-label'),
    btnSimPrev: document.getElementById('btn-sim-prev'),
    btnSimNext: document.getElementById('btn-sim-next'),
    btnSimStop: document.getElementById('btn-sim-stop'),
    simPhaseBadge: document.getElementById('sim-phase-badge'),
    simLegText: document.getElementById('sim-leg-text'),
    simMetaText: document.getElementById('sim-meta-text'),
    simSpeedBtns: Array.from(document.querySelectorAll('[data-sim-speed]')),
    chkSimFollow: document.getElementById('chk-sim-follow'),
    simScrubber: document.getElementById('sim-scrubber'),
    simPercent: document.getElementById('sim-percent'),
  };

  function announce(msg) {
    el.statusRegion.textContent = '';
    requestAnimationFrame(() => {
      el.statusRegion.textContent = msg;
    });
  }

  // =========================================================================
  // Apply Language to DOM
  // =========================================================================

  function populateLangSelect() {
    if (!el.langSelect) return;
    el.langSelect.innerHTML = '';
    for (const lang of SUPPORTED_LANGUAGES) {
      const opt = document.createElement('option');
      opt.value = lang.code;
      opt.textContent = `${lang.short || lang.code.toUpperCase()} · ${lang.nativeName || lang.name}`;
      el.langSelect.append(opt);
    }
  }
  populateLangSelect();

  async function ensureLocaleLoaded(code) {
    if (compiledUiCache.has(code)) return true;
    if (window.SurveyLocales && window.SurveyLocales.locales && window.SurveyLocales.locales[code]) {
      const pack = window.SurveyLocales.locales[code];
      if (pack && pack.ui) {
        compiledUiCache.set(code, compileUiLocale(pack.ui));
        if (pack.planner && typeof P.registerPlannerLocale === 'function') {
          P.registerPlannerLocale(code, pack.planner);
        }
        return true;
      }
    }
    try {
      const res = await fetch(`${ASSET_BASE}locales/${code}.json`);
      if (res.ok) {
        const pack = await res.json();
        if (pack && pack.ui) {
          compiledUiCache.set(code, compileUiLocale(pack.ui));
          if (pack.planner && typeof P.registerPlannerLocale === 'function') {
            P.registerPlannerLocale(code, pack.planner);
          }
          return true;
        }
      }
    } catch {
      // Fallback to script tag injection (works offline / file://)
    }
    return await new Promise((resolve) => {
      const script = document.createElement('script');
      script.src = `${ASSET_BASE}locales/lang-${code}.js`;
      script.onload = () => {
        const pack = window.SurveyLocales && window.SurveyLocales.locales && window.SurveyLocales.locales[code];
        if (pack && pack.ui) {
          compiledUiCache.set(code, compileUiLocale(pack.ui));
          if (pack.planner && typeof P.registerPlannerLocale === 'function') {
            P.registerPlannerLocale(code, pack.planner);
          }
          resolve(true);
        } else {
          resolve(false);
        }
      };
      script.onerror = () => resolve(false);
      document.head.appendChild(script);
    });
  }

  function applyLanguage(newLang, persist = true) {
    const prevDefaultName = t().defaultMissionName;
    const resolved = normalizeLangCode(newLang) || 'en';
    if (!compiledUiCache.has(resolved)) {
      ensureLocaleLoaded(resolved).then((loaded) => {
        if (loaded) applyLanguage(resolved, persist);
      });
      return;
    }
    state.lang = resolved;
    const dict = t();

    if (persist) {
      try {
        localStorage.setItem('survey-obstacle-lang', state.lang);
      } catch {
        // Ignore storage errors
      }
    }

    document.documentElement.lang = state.lang;
    document.title = dict.pageTitle;
    const metaDesc = document.querySelector('meta[name="description"]');
    if (metaDesc) metaDesc.setAttribute('content', dict.pageDescription);

    document.querySelectorAll('[data-i18n]').forEach((node) => {
      const key = node.dataset.i18n;
      if (typeof dict[key] === 'string') {
        node.textContent = dict[key];
      }
    });
    document.querySelectorAll('[data-i18n-title]').forEach((node) => {
      const key = node.dataset.i18nTitle;
      if (typeof dict[key] === 'string') {
        node.setAttribute('title', dict[key]);
      }
    });
    document.querySelectorAll('[data-i18n-aria]').forEach((node) => {
      const key = node.dataset.i18nAria;
      if (typeof dict[key] === 'string') {
        node.setAttribute('aria-label', dict[key]);
      }
    });
    document.querySelectorAll('[data-i18n-alt]').forEach((node) => {
      const key = node.dataset.i18nAlt;
      if (typeof dict[key] === 'string') {
        node.setAttribute('alt', dict[key]);
      }
    });
    document.querySelectorAll('[data-i18n-placeholder]').forEach((node) => {
      const key = node.dataset.i18nPlaceholder;
      if (typeof dict[key] === 'string') {
        node.setAttribute('placeholder', dict[key]);
      }
    });

    if (el.langSelect) {
      el.langSelect.value = state.lang;
    }

    // Update default mission filename only if user hasn't customized it
    if (!el.inputMissionName.value || el.inputMissionName.value === prevDefaultName) {
      el.inputMissionName.value = dict.defaultMissionName;
    }

    // Update preset obstacle display names
    state.obstacles.forEach((obs) => {
      if (obs.presetKey && dict.presetNames[obs.presetKey]) {
        obs.name = dict.presetNames[obs.presetKey];
      }
    });

    updateDrawBanner();
    updateCornerBanner();
    updateAutoOptimizeUI();
    updateCameraReadout();
    if (state.surveyPolygon.length > 0 || state.lastResult) {
      recomputeAndRender();
    } else {
      updateSimControlsUI();
    }
  }

  if (el.langSelect) {
    el.langSelect.addEventListener('change', () => applyLanguage(el.langSelect.value, true));
  }

  // =========================================================================
  // Toolbar Keyboard Navigation Fallback (when focusgroup unsupported)
  // =========================================================================

  if (!('focusGroup' in HTMLElement.prototype)) {
    const items = Array.from(el.toolbar.querySelectorAll('button'));
    items.forEach((btn, i) => btn.setAttribute('tabindex', i === 0 ? '0' : '-1'));
    el.toolbar.addEventListener('focusin', (e) => {
      const target = e.target.closest('button');
      if (!target || !items.includes(target)) return;
      items.forEach((btn) => btn.setAttribute('tabindex', btn === target ? '0' : '-1'));
    });
    el.toolbar.addEventListener('keydown', (e) => {
      const idx = items.indexOf(document.activeElement);
      if (idx < 0) return;
      let next = -1;
      if (e.key === 'ArrowRight') next = (idx + 1) % items.length;
      else if (e.key === 'ArrowLeft') next = (idx - 1 + items.length) % items.length;
      else if (e.key === 'Home') next = 0;
      else if (e.key === 'End') next = items.length - 1;
      if (next >= 0) {
        e.preventDefault();
        items[next].focus();
      }
    });
  }

  // =========================================================================
  // Mode Management & Drawing Workflow
  // =========================================================================

  function setMode(newMode) {
    state.mode = newMode;
    state.draftPoints = [];
    state.draftCircleCenter = null;
    state.draftCirclePreviewRadius = 0;
    if (newMode !== 'select') {
      state.selectedObstacleId = null;
      state.selectedVertexIndex = null;
    }
    layers.draft.clearLayers();

    el.toolButtons.forEach((btn) => {
      btn.setAttribute('aria-pressed', btn.dataset.mode === newMode ? 'true' : 'false');
    });

    el.mapContainer.classList.toggle('mode-draw', newMode !== 'select');
    updateDrawBanner();
    updateCornerBanner();
    if (state.lastResult) {
      renderMap(state.lastResult);
    } else {
      renderHandles();
    }
  }

  function updateDrawBanner() {
    if (state.mode === 'select') {
      el.drawBanner.hidden = true;
      return;
    }
    const dict = t();
    el.drawBanner.hidden = false;
    el.btnDrawUndo.hidden = state.mode === 'home' || state.mode === 'obstacle-circle';
    el.btnDrawFinish.hidden = state.mode === 'home' || state.mode === 'obstacle-circle';

    if (state.mode === 'corridor' || state.mode === 'area') {
      const corridor = state.mode === 'corridor';
      el.drawBannerText.textContent = (corridor ? dict.corridorDraw : dict.areaAdd) + ' · ' +
        state.draftPoints.length + ' / ' + (corridor ? 2 : 3) + '+';
      el.btnDrawFinish.setAttribute('aria-disabled', String(state.draftPoints.length < (corridor ? 2 : 3)));
    } else if (state.mode === 'survey') {
      el.drawBannerText.textContent =
        state.draftPoints.length === 0
          ? dict.drawSurveyStart
          : dict.drawSurveyProgress(state.draftPoints.length);
      el.btnDrawFinish.setAttribute('aria-disabled', state.draftPoints.length < 3 ? 'true' : 'false');
    } else if (state.mode === 'obstacle-poly') {
      el.drawBannerText.textContent =
        state.draftPoints.length === 0
          ? dict.drawObsStart
          : dict.drawObsProgress(state.draftPoints.length);
      el.btnDrawFinish.setAttribute('aria-disabled', state.draftPoints.length < 3 ? 'true' : 'false');
    } else if (state.mode === 'obstacle-circle') {
      el.drawBannerText.textContent = !state.draftCircleCenter
        ? dict.drawCircleStart
        : dict.drawCircleProgress(Math.max(3, Math.round(state.draftCirclePreviewRadius)));
    } else if (state.mode === 'home') {
      el.drawBannerText.textContent = dict.drawHomePrompt;
    }
  }

  function finishDraftPolygon() {
    if (state.draftPoints.length < (state.mode === 'corridor' ? 2 : 3)) return;
    const dict = t();
    deactivateAutoOptimize();
    if (state.mode === 'corridor') {
      const strip = P.buildCorridor(state.draftPoints, Number(corridorWidth.value));
      if (!strip) {
        el.drawBannerText.textContent = dict.invalidGeometry;
        return;
      }
      resetAreas();
      state.surveyPolygon = strip.surveyPolygon;
      Object.assign(state.options, strip.options, { startVertexIndex: null, boundaryInset: 0 });
      state.vertexOffsets = state.surveyPolygon.map(() => 0);
      syncControlsFromOptions();
    } else if (state.mode === 'area') {
      state.options.additionalPolygons.push(state.draftPoints.map(({ lat, lon }) => ({ lat, lon })));
    } else if (state.mode === 'survey') {
      resetAreas();
      state.surveyPolygon = state.draftPoints.map((p) => ({ lat: p.lat, lon: p.lon }));
      state.vertexOffsets = new Array(state.surveyPolygon.length).fill(0);
      state.selectedVertexIndex = null;
      state.options.startVertexIndex = null;
      announce(dict.annSurveyCreated(state.surveyPolygon.length));
      trackEvent('map-created', 'Survey Map Created');
    } else if (state.mode === 'obstacle-poly') {
      state.obstacles.push({
        id: nextObsId++,
        type: 'polygon',
        name: dict.newPolyObstacle(state.obstacles.length + 1),
        vertices: state.draftPoints.map((p) => ({ lat: p.lat, lon: p.lon })),
        inclusion: false,
      });
      announce(dict.annPolyAdded);
    }
    setMode('select');
    recomputeAndRender();
  }

  function renderDraft(cursorLatLng) {
    layers.draft.clearLayers();
    if (['survey', 'obstacle-poly', 'area', 'corridor'].includes(state.mode)) {
      const color = state.mode === 'obstacle-poly' ? '#ef4444' : '#3b82f6';
      const pts = state.draftPoints.map((p) => [p.lat, p.lon]);
      if (pts.length >= 2) {
        const shape = state.mode === 'corridor' ? L.polyline : L.polygon;
        shape(pts, { color, weight: 2, dashArray: '6 4', fillOpacity: 0.14 }).addTo(layers.draft);
      }
      if (pts.length >= 1 && cursorLatLng) {
        L.polyline([pts[pts.length - 1], [cursorLatLng.lat, cursorLatLng.lng]], {
          color,
          weight: 2,
          dashArray: '4 4',
        }).addTo(layers.draft);
      }
      state.draftPoints.forEach((p, idx) => {
        const marker = L.circleMarker([p.lat, p.lon], {
          radius: idx === 0 && state.draftPoints.length >= 3 ? 7 : 5,
          color: '#fff',
          weight: 2,
          fillColor: idx === 0 ? '#facc15' : color,
          fillOpacity: 1,
        }).addTo(layers.draft);
        if (state.mode !== 'corridor' && idx === 0 && state.draftPoints.length >= 3) {
          marker.on('click', (ev) => {
            L.DomEvent.stopPropagation(ev);
            finishDraftPolygon();
          });
        }
      });
    } else if (state.mode === 'obstacle-circle' && state.draftCircleCenter) {
      const center = state.draftCircleCenter;
      const r = Math.max(3, state.draftCirclePreviewRadius || 15);
      L.circle([center.lat, center.lon], {
        radius: r,
        color: '#ef4444',
        weight: 2,
        dashArray: '6 4',
        fillColor: '#ef4444',
        fillOpacity: 0.2,
      }).addTo(layers.draft);
      L.circleMarker([center.lat, center.lon], {
        radius: 5,
        color: '#fff',
        fillColor: '#ef4444',
        fillOpacity: 1,
      }).addTo(layers.draft);
    }
  }

  function startObstacleBodyDrag(obs, e) {
    if (state.mode !== 'select') return;
    if (e.originalEvent && e.originalEvent.button !== 0) return;
    L.DomEvent.stopPropagation(e);
    if (sim.running) pauseSim();
    state.selectedObstacleId = obs.id;
    obstacleDrag = {
      obs,
      startLatLng: e.latlng,
      origVertices: obs.type === 'polygon' ? obs.vertices.map((v) => ({ lat: v.lat, lon: v.lon })) : null,
      origCenter: obs.type === 'circle' ? { lat: obs.center.lat, lon: obs.center.lon } : null,
      moved: false,
    };
    map.dragging.disable();
    el.mapContainer.classList.add('dragging-obstacle');
    layers.handles.clearLayers();
    renderObstacleList();
  }

  function finishObstacleBodyDrag() {
    if (!obstacleDrag) return;
    const wasMoved = obstacleDrag.moved;
    obstacleDrag = null;
    map.dragging.enable();
    el.mapContainer.classList.remove('dragging-obstacle');
    if (wasMoved) deactivateAutoOptimize();
    recomputeAndRender();
    if (wasMoved) {
      // Suppress accidental map click right after drag release
      ignoreNextMapClick = true;
      setTimeout(() => {
        ignoreNextMapClick = false;
      }, 60);
    }
  }

  let ignoreNextMapClick = false;
  window.addEventListener('mouseup', finishObstacleBodyDrag);

  map.on('click', (e) => {
    if (ignoreNextMapClick) return;
    const coord = { lat: e.latlng.lat, lon: e.latlng.lng };
    if (state.mode === 'select') {
      let changed = false;
      if (state.selectedObstacleId !== null) {
        state.selectedObstacleId = null;
        changed = true;
      }
      if (state.selectedVertexIndex !== null) {
        state.selectedVertexIndex = null;
        changed = true;
      }
      if (changed) {
        updateCornerBanner();
        if (state.lastResult) renderMap(state.lastResult);
        renderObstacleList();
      }
      return;
    }
    if (['survey', 'obstacle-poly', 'area', 'corridor'].includes(state.mode)) {
      if (state.mode !== 'corridor' && state.draftPoints.length >= 3) {
        const firstPx = map.latLngToContainerPoint([state.draftPoints[0].lat, state.draftPoints[0].lon]);
        const currPx = map.latLngToContainerPoint(e.latlng);
        if (firstPx.distanceTo(currPx) < 14) {
          finishDraftPolygon();
          return;
        }
      }
      state.draftPoints.push(coord);
      updateDrawBanner();
      renderDraft(e.latlng);
    } else if (state.mode === 'obstacle-circle') {
      if (!state.draftCircleCenter) {
        state.draftCircleCenter = coord;
        state.draftCirclePreviewRadius = 15;
        updateDrawBanner();
        renderDraft(e.latlng);
      } else {
        const radius = Math.max(3, Math.round(P.geoDistance(state.draftCircleCenter, coord)));
        deactivateAutoOptimize();
        state.obstacles.push({
          id: nextObsId++,
          type: 'circle',
          name: t().newCircleObstacle(state.obstacles.length + 1),
          center: state.draftCircleCenter,
          radius,
          inclusion: false,
        });
        announce(t().annCircleAdded(radius));
        setMode('select');
        recomputeAndRender();
      }
    } else if (state.mode === 'home') {
      deactivateAutoOptimize();
      state.homePosition = coord;
      announce(t().annHomeUpdated);
      setMode('select');
      recomputeAndRender();
    }
  });

  map.on('mousemove', (e) => {
    if (obstacleDrag) {
      const dLat = e.latlng.lat - obstacleDrag.startLatLng.lat;
      const dLon = e.latlng.lng - obstacleDrag.startLatLng.lng;
      if (Math.abs(dLat) > 1e-8 || Math.abs(dLon) > 1e-8) {
        obstacleDrag.moved = true;
        deactivateAutoOptimize();
      }
      if (obstacleDrag.obs.type === 'polygon') {
        obstacleDrag.obs.vertices = obstacleDrag.origVertices.map((v) => ({
          lat: v.lat + dLat,
          lon: v.lon + dLon,
        }));
      } else if (obstacleDrag.obs.type === 'circle') {
        obstacleDrag.obs.center = {
          lat: obstacleDrag.origCenter.lat + dLat,
          lon: obstacleDrag.origCenter.lon + dLon,
        };
      }
      recomputeAndRenderLight();
      return;
    }
    if (['survey', 'obstacle-poly', 'area', 'corridor'].includes(state.mode)) {
      if (state.draftPoints.length > 0) renderDraft(e.latlng);
    } else if (state.mode === 'obstacle-circle' && state.draftCircleCenter) {
      state.draftCirclePreviewRadius = P.geoDistance(state.draftCircleCenter, {
        lat: e.latlng.lat,
        lon: e.latlng.lng,
      });
      updateDrawBanner();
      renderDraft(e.latlng);
    }
  });

  map.on('dblclick', (e) => {
    if (['survey', 'obstacle-poly', 'area', 'corridor'].includes(state.mode)) {
      L.DomEvent.stopPropagation(e);
      if (state.draftPoints.length > (state.mode === 'corridor' ? 2 : 3)) {
        const a = state.draftPoints[state.draftPoints.length - 1];
        const b = state.draftPoints[state.draftPoints.length - 2];
        if (P.geoDistance(a, b) < 0.5) state.draftPoints.pop();
      }
      finishDraftPolygon();
    }
  });

  document.addEventListener('keydown', (e) => {
    if (e.key === 'Escape' && el.searchPopover && !el.searchPopover.hidden) {
      setSearchOpen(false);
      return;
    }
    if (e.target && ['INPUT', 'TEXTAREA'].includes(e.target.tagName)) return;
    if (e.key === 'Escape' && state.mode !== 'select') {
      setMode('select');
    } else if (e.key === 'Enter' && (['survey', 'obstacle-poly', 'area', 'corridor'].includes(state.mode))) {
      finishDraftPolygon();
    } else if ((e.key === 'Backspace' || (e.ctrlKey && e.key.toLowerCase() === 'z')) && state.draftPoints.length > 0) {
      e.preventDefault();
      state.draftPoints.pop();
      updateDrawBanner();
      renderDraft(null);
    }
  });

  // =========================================================================
  // Core Recompute & Map Rendering
  // =========================================================================

  function ensureVertexOffsetsAligned() {
    const n = state.surveyPolygon.length;
    while (state.vertexOffsets.length < n) state.vertexOffsets.push(0);
    if (state.vertexOffsets.length > n) state.vertexOffsets.length = n;
    if (state.selectedVertexIndex !== null && state.selectedVertexIndex >= n) {
      state.selectedVertexIndex = null;
    }
    if (state.options.startVertexIndex !== null && state.options.startVertexIndex >= n) {
      state.options.startVertexIndex = null;
    }
  }

  function updateAutoOptimizeUI() {
    const dict = t();
    const canOptimize = state.surveyPolygon.length >= 3;
    el.btnAutoOptimize.setAttribute('aria-disabled', canOptimize ? 'false' : 'true');
    const active = Boolean(state.autoOptimize.active && canOptimize);
    el.btnAutoOptimize.setAttribute('aria-pressed', active ? 'true' : 'false');
    el.autoOptimizePill.hidden = !active;

    if (active && state.autoOptimize.bestDistance !== null) {
      el.autoOptimizeStatus.hidden = false;
      const distStr = formatDist(state.autoOptimize.bestDistance);
      if (state.autoOptimize.improvementMeters > 0.5) {
        el.autoOptimizeStatus.textContent = dict.autoOptStatusSaved(
          state.autoOptimize.bestAngle,
          distStr,
          formatDist(state.autoOptimize.improvementMeters)
        );
      } else {
        el.autoOptimizeStatus.textContent = dict.autoOptStatusOptimal(state.autoOptimize.bestAngle, distStr);
      }
    } else {
      el.autoOptimizeStatus.hidden = true;
    }
  }

  function deactivateAutoOptimize() {
    if (!state.autoOptimize.active) return;
    state.autoOptimize.active = false;
    updateAutoOptimizeUI();
  }

  function runAutoOptimize() {
    if (state.surveyPolygon.length < 3) return;
    ensureVertexOffsetsAligned();
    const opt = P.findOptimalSurveyPlan({
      surveyPolygon: state.surveyPolygon,
      obstacles: state.obstacles,
      options: {
        ...state.options,
        vertexOffsets: state.vertexOffsets,
        lang: state.lang,
        homePosition: state.homePosition,
      },
    });
    if (!opt.ok) {
      deactivateAutoOptimize();
      recomputeAndRender();
      return;
    }

    state.options.gridAngle = opt.bestAngle;
    if (state.options.startVertexIndex === null) {
      state.options.entryPoint = opt.bestEntryPoint;
    }
    state.options.optimizeOrder = true;
    syncControlsFromOptions();

    state.autoOptimize = {
      active: true,
      bestAngle: opt.bestAngle,
      bestEntryPoint: opt.bestEntryPoint,
      bestDistance: opt.result.stats.totalDistance,
      improvementMeters: opt.improvementMeters,
      evaluatedCount: opt.evaluatedCount,
    };
    updateAutoOptimizeUI();
    recomputeAndRender();
    announce(t().annAutoOptApplied(opt.bestAngle, formatDist(opt.result.stats.totalDistance)));
    trackEvent('auto-optimize', 'Auto-Optimize Route');
  }

  function clearStartCorner() {
    if (state.options.startVertexIndex === null) return;
    state.options.startVertexIndex = null;
    deactivateAutoOptimize();
    announce(t().annStartCornerCleared);
    recomputeAndRender();
  }

  function updateCornerBanner() {
    ensureVertexOffsetsAligned();
    const dict = t();

    // Sync sidebar entry-corner status
    const startIdx = state.options.startVertexIndex;
    if (startIdx !== null && startIdx < state.surveyPolygon.length) {
      el.startCornerStatus.hidden = false;
      el.startCornerStatusText.textContent = dict.cornerStartStatus(startIdx + 1);
      el.entryBtns.forEach((b) => b.setAttribute('aria-pressed', 'false'));
    } else {
      el.startCornerStatus.hidden = true;
      el.entryBtns.forEach((b) =>
        b.setAttribute('aria-pressed', Number(b.dataset.entry) === state.options.entryPoint ? 'true' : 'false')
      );
    }

    const idx = state.selectedVertexIndex;
    if (state.mode !== 'select' || idx === null || idx < 0 || idx >= state.surveyPolygon.length) {
      el.cornerBanner.hidden = true;
      return;
    }

    el.cornerBanner.hidden = false;
    el.cornerBannerTitle.textContent = dict.cornerTitle(idx + 1);
    const isStartCorner = state.options.startVertexIndex === idx;
    el.cornerStartBadge.hidden = !isStartCorner;
    el.btnCornerToggleStart.dataset.action = isStartCorner ? 'clear' : 'set';
    el.btnCornerToggleStart.textContent = isStartCorner ? dict.cornerClearStartBtn : dict.cornerSetStartBtn;

    const val = Number(state.vertexOffsets[idx]) || 0;
    el.inputCornerOffset.value = String(Math.max(-25, Math.min(30, val)));
    el.numCornerOffset.value = String(val);

    const anyCustom = state.vertexOffsets.some((o) => Math.abs(o) > 1e-6);
    el.btnCornersResetAll.hidden = !anyCustom;
  }

  function renderSurveyLayers(result) {
    if (state.surveyPolygon.length < 3) return;
    for (const ring of state.options.additionalPolygons) {
      L.polygon(ring.map(p => [p.lat, p.lon]), {
        color: '#60a5fa', weight: 2, fillOpacity: .10, interactive: false,
      }).addTo(layers.survey);
    }
    if (result && result.boundaryAdjusted) {
      // Original outer polygon shown as subtle dashed frame
      L.polygon(
        state.surveyPolygon.map((c) => [c.lat, c.lon]),
        {
          color: '#60a5fa',
          weight: 1.8,
          dashArray: '6 5',
          fillColor: '#3b82f6',
          fillOpacity: 0.05,
          interactive: false,
        }
      ).addTo(layers.survey);

      // Effective shrunk/expanded inner area
      if (result.effectiveSurveyRingsGeo) {
        for (const ring of result.effectiveSurveyRingsGeo) {
          if (ring.length < 3) continue;
          L.polygon(
            ring.map((c) => [c.lat, c.lon]),
            {
              color: '#2dd4bf',
              weight: 2.3,
              fillColor: '#14b8a6',
              fillOpacity: 0.14,
              interactive: false,
            }
          ).addTo(layers.survey);
        }
      }

      // Corner shift connector ticks
      if (result.adjustedVerticesGeo && result.adjustedVerticesGeo.length === state.surveyPolygon.length) {
        for (let i = 0; i < state.surveyPolygon.length; ++i) {
          const orig = state.surveyPolygon[i];
          const adj = result.adjustedVerticesGeo[i];
          if (P.geoDistance(orig, adj) > 0.15) {
            L.polyline(
              [
                [orig.lat, orig.lon],
                [adj.lat, adj.lon],
              ],
              {
                color: '#2dd4bf',
                weight: 1.4,
                dashArray: '3 3',
                opacity: 0.85,
                interactive: false,
              }
            ).addTo(layers.survey);
          }
        }
      }
    } else {
      L.polygon(
        state.surveyPolygon.map((c) => [c.lat, c.lon]),
        {
          color: '#60a5fa',
          weight: 2.2,
          fillColor: '#3b82f6',
          fillOpacity: 0.14,
          interactive: false,
        }
      ).addTo(layers.survey);
    }
  }

  function getActiveBatteryPart() {
    const split = state.battery.splitResult;
    if (!state.battery.enabled || !split || !split.ok || split.missions.length <= 1) return null;
    if (state.battery.selectedIndex >= 1 && state.battery.selectedIndex <= split.missions.length) {
      return split.missions[state.battery.selectedIndex - 1];
    }
    return null;
  }

  function updateCameraReadout() {
    if (!el.cameraReadout || typeof P.computeCameraFootprint !== 'function') return;
    const isCustom = state.camera.preset === 'custom';
    if (el.customCameraFields) el.customCameraFields.hidden = !isCustom;
    const fp = P.computeCameraFootprint({
      preset: isCustom ? null : state.camera.preset,
      altitude: state.options.altitude,
      sensorWidthMm: isCustom ? state.camera.sensorWidthMm : undefined,
      sensorHeightMm: isCustom ? state.camera.sensorHeightMm : undefined,
      focalLengthMm: isCustom ? state.camera.focalLengthMm : undefined,
      imageWidthPx: isCustom ? state.camera.imageWidthPx : undefined,
      frontOverlap: state.camera.frontOverlap,
      sideOverlap: state.camera.sideOverlap,
    });
    el.cameraReadout.textContent = t().cameraReadout(
      fp.gsdCmPerPx.toFixed(2),
      fp.spacing.toFixed(1),
      fp.triggerDistance.toFixed(1)
    );
    return fp;
  }

  function renderBatteryUI() {
    if (!el.batterySummary || !el.batteryChips) return;
    const split = state.battery.splitResult;
    if (state.battery.enabled && split && !split.ok) {
      el.batterySummary.hidden = false;
      el.batterySummary.textContent = (state.battery.splitResult?.error || t().batteryExceeded);
      el.batteryChips.hidden = true;
      el.batteryChips.replaceChildren();
      return;
    }
    if (!state.battery.enabled || !split || !split.ok || split.missions.length === 0) {
      el.batterySummary.hidden = true;
      el.batteryChips.hidden = true;
      el.batteryChips.innerHTML = '';
      return;
    }

    const dict = t();
    el.batterySummary.hidden = false;
    if (split.batteryCount === 1) {
      el.batterySummary.textContent = dict.batterySingleNote(formatDuration(split.missions[0].estimatedTimeSeconds));
      el.batteryChips.hidden = true;
      el.batteryChips.innerHTML = '';
      return;
    }

    el.batterySummary.textContent = dict.batterySummary(
      split.batteryCount,
      formatDuration(split.usableTimeSec)
    );
    el.batteryChips.hidden = false;
    el.batteryChips.innerHTML = '';

    const allBtn = document.createElement('button');
    allBtn.type = 'button';
    allBtn.className = 'chip-btn battery-chip';
    allBtn.setAttribute('aria-pressed', state.battery.selectedIndex === 0 ? 'true' : 'false');
    allBtn.textContent = dict.batteryAllLabel;
    allBtn.addEventListener('click', () => {
      state.battery.selectedIndex = 0;
      refreshActiveBatteryView();
    });
    el.batteryChips.append(allBtn);

    for (const part of split.missions) {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'chip-btn battery-chip';
      btn.setAttribute('aria-pressed', state.battery.selectedIndex === part.index ? 'true' : 'false');
      const dot = document.createElement('i');
      dot.className = 'battery-dot';
      dot.style.background = part.color;
      const lbl = document.createElement('span');
      lbl.textContent = dict.batteryChipLabel(part.index, formatDuration(part.estimatedTimeSeconds));
      btn.append(dot, lbl);
      btn.addEventListener('click', () => {
        state.battery.selectedIndex = part.index;
        refreshActiveBatteryView();
      });
      el.batteryChips.append(btn);
    }
  }

  function refreshActiveBatteryView() {
    if (!state.lastResult) return;
    const activePart = getActiveBatteryPart();
    const displayRes = activePart ? activePart.result : state.lastResult;
    renderBatteryUI();
    renderMap(state.lastResult);
    renderStats(displayRes);
    updateExportState(state.lastResult);
    syncSimulationTrack(displayRes);
  }

  const areaAdd = document.querySelector('#area-add');
  const areaRemove = document.querySelector('#area-remove');
  const corridorWidth = document.querySelector('#corridor-width');
  function beginArea(mode) {
    setMode(mode);
    if (matchMedia('(max-width: 900px)').matches) setSidebarCollapsed(true);
  }
  areaAdd.onclick = () => beginArea('area');
  areaRemove.onclick = () => {
    deactivateAutoOptimize();
    state.options.additionalPolygons.pop();
    recomputeAndRender();
  };
  document.querySelector('#corridor-draw').onclick = () => {
    if (corridorWidth.value && corridorWidth.reportValidity()) beginArea('corridor');
    else corridorWidth.focus();
  };
  function resetAreas() {
    state.options.additionalPolygons = [];
    state.options.clipToBoundary = false;
  }
  function updateAreaControls() {
    const count = state.options.additionalPolygons.length + Number(state.surveyPolygon.length >= 3);
    areaAdd.disabled = count === 0;
    areaRemove.disabled = count < 2;
    document.querySelector('#area-summary').textContent = interp(t().areaCount, { count });
  }

  const compareButton = document.querySelector('#compare-run');
  const compareResults = document.querySelector('#compare-results');
  let worker;
  function resetComparison() {
    worker?.terminate();
    worker = null;
    compareButton.disabled = !state.lastResult?.ok;
    compareResults.replaceChildren();
  }
  function showAlternatives(list) {
    resetComparison();
    if (!list.length) compareResults.textContent = t().coverageUnavailable;
    for (const item of list) {
      const row = document.createElement('button');
      row.type = 'button';
      const label = document.createElement('strong');
      label.textContent = t()['compare_' + item.objective] + ' · ' + item.angle + '°';
      const values = document.createElement('span');
      values.textContent = [formatDist(item.distance), formatDuration(item.seconds),
        '↱ ' + item.turns, item.coverage.toFixed(1) + '%',
        item.energyWh == null ? '' : item.energyWh.toFixed(1) + ' Wh'].filter(Boolean).join(' · ');
      row.append(label, values);
      row.onclick = () => {
        deactivateAutoOptimize();
        state.options.gridAngle = item.angle;
        state.options.optimizeOrder = true;
        syncControlsFromOptions();
        recomputeAndRender();
        fitToMission();
      };
      compareResults.append(row);
    }
  }
  compareButton.onclick = () => {
    resetComparison();
    const input = { surveyPolygon: state.surveyPolygon, obstacles: state.obstacles,
      options: { ...state.options, vertexOffsets: state.vertexOffsets, homePosition: state.homePosition } };
    const camera = updateCameraReadout();
    const turnSeconds = Math.max(0, Math.min(60, Number(document.querySelector('#turn-time').value)));
    const power = { cruise: Number(document.querySelector('#cruise-power').value),
      turn: Number(document.querySelector('#turn-power').value) };
    compareButton.disabled = true;
    compareResults.textContent = t().compareBusy;
    const fallback = () => showAlternatives(P.compareSurveyPlans(input, camera, turnSeconds, power));
    try {
      worker = new Worker(ASSET_BASE + 'compare-worker.js');
      worker.onmessage = event => showAlternatives(event.data);
      worker.onerror = event => { event.preventDefault(); fallback(); };
      worker.postMessage({ input, camera, turnSeconds, power });
    } catch {
      fallback();
    }
  };
  document.querySelector('#compare-panel').addEventListener('change', resetComparison);
  for (const input of [el.selCameraPreset, el.numFrontOverlap, el.numSideOverlap,
    el.numCamSw, el.numCamSh, el.numCamFl, el.numCamIw]) input.addEventListener('change', resetComparison);

  function recomputeAndRender() {
    updateAreaControls();
    ensureVertexOffsetsAligned();
    const planOptions = {
      ...state.options,
      vertexOffsets: state.vertexOffsets,
      lang: state.lang,
      homePosition: state.homePosition,
    };
    const result = P.planSurvey({
      surveyPolygon: state.surveyPolygon,
      obstacles: state.obstacles,
      options: planOptions,
    });
    state.lastResult = result;
    resetComparison();

    if (state.battery.enabled && result.ok && typeof P.splitMissionByBattery === 'function') {
      const split = P.splitMissionByBattery({
        result,
        surveyPolygon: state.surveyPolygon,
        obstacles: state.obstacles,
        options: planOptions,
        maxFlightTimeSec: state.battery.maxMinutes * 60,
        reservePercent: state.battery.reservePercent,
      });
      state.battery.splitResult = split;
      if (split.batteryCount <= 1 || state.battery.selectedIndex > split.batteryCount) {
        state.battery.selectedIndex = 0;
      }
    } else {
      state.battery.splitResult = null;
      state.battery.selectedIndex = 0;
    }

    const activePart = getActiveBatteryPart();
    const displayRes = activePart ? activePart.result : result;

    updateCameraReadout();
    renderBatteryUI();
    renderMap(result);
    renderStats(displayRes);
    renderObstacleList();
    updateCornerBanner();
    updateAutoOptimizeUI();
    updateExportState(result);
    syncSimulationTrack(displayRes);
    recordProject(document.activeElement?.type === 'range' ? document.activeElement.id : null);
  }

  function renderMap(result) {
    layers.survey.clearLayers();
    layers.clearance.clearLayers();
    layers.obstacles.clearLayers();
    layers.route.clearLayers();
    layers.waypoints.clearLayers();

    renderSurveyLayers(result);

    if (state.options.showClearance && result.expandedObstacleRingsGeo) {
      for (const ring of result.expandedObstacleRingsGeo) {
        if (ring.length < 3) continue;
        L.polygon(
          ring.map((c) => [c.lat, c.lon]),
          {
            color: '#f59e0b',
            weight: 1.5,
            dashArray: '5 4',
            fillColor: '#f59e0b',
            fillOpacity: 0.1,
            interactive: false,
          }
        ).addTo(layers.clearance);
      }
    }

    const canDragObs = state.mode === 'select';
    const dict = t();
    for (const obs of state.obstacles) {
      const label = obstacleDisplayName(obs);
      const isSelected = obs.id === state.selectedObstacleId;
      const strokeColor = isSelected ? '#facc15' : obs.inclusion ? '#22c55e' : '#ef4444';
      const fillColor = obs.inclusion ? '#22c55e' : '#ef4444';
      const commonStyle = {
        color: strokeColor,
        weight: isSelected ? 3.2 : 2.2,
        fillColor,
        fillOpacity: isSelected ? 0.44 : obs.inclusion ? 0.1 : 0.34,
        interactive: canDragObs,
        className: canDragObs ? 'obstacle-draggable' : '',
      };

      if (obs.type === 'polygon' && obs.vertices.length >= 3) {
        const shape = L.polygon(
          obs.vertices.map((c) => [c.lat, c.lon]),
          commonStyle
        )
          .bindTooltip(canDragObs ? dict.obstacleDragTooltip(label) : label, { sticky: true })
          .addTo(layers.obstacles);
        if (canDragObs) {
          shape.on('mousedown', (e) => startObstacleBodyDrag(obs, e));
          shape.on('click', (e) => L.DomEvent.stopPropagation(e));
        }
      } else if (obs.type === 'circle' && obs.center && obs.radius > 0) {
        const shape = L.circle([obs.center.lat, obs.center.lon], {
          radius: obs.radius,
          ...commonStyle,
        })
          .bindTooltip(canDragObs ? `${dict.obstacleDragTooltip(label)} (r=${obs.radius} m)` : `${label} (r=${obs.radius} m)`, {
            sticky: true,
          })
          .addTo(layers.obstacles);
        if (canDragObs) {
          shape.on('mousedown', (e) => startObstacleBodyDrag(obs, e));
          shape.on('click', (e) => L.DomEvent.stopPropagation(e));
        }
      }
    }

    if (result.ok && result.waypoints.length >= 2) {
      const split = state.battery.enabled ? state.battery.splitResult : null;
      const activePart = getActiveBatteryPart();
      const showMultiBattery = Boolean(split && split.ok && split.batteryCount > 1);
      const displayRes = activePart ? activePart.result : result;

      if (showMultiBattery && !activePart) {
        for (const part of split.missions) {
          if (part.approachPoints.length >= 1 && part.waypoints.length > 0) {
            const apLine = [part.homePosition, ...part.approachPoints, part.waypoints[0].coord];
            L.polyline(apLine.map((c) => [c.lat, c.lon]), {
              color: '#22c55e',
              weight: 2.2,
              dashArray: '6 5',
              opacity: 0.78,
            }).addTo(layers.route);
          }
          for (const seg of part.transitSegments) {
            L.polyline([[seg[0].lat, seg[0].lon], [seg[1].lat, seg[1].lon]], {
              color: '#38bdf8',
              weight: 2.6,
              dashArray: '6 5',
              opacity: 0.9,
            }).addTo(layers.route);
          }
          for (const seg of part.coverageSegments) {
            L.polyline([[seg[0].lat, seg[0].lon], [seg[1].lat, seg[1].lon]], {
              color: part.color,
              weight: 3.6,
              opacity: 1,
            }).addTo(layers.route);
          }
          if (part.departurePoints.length >= 1 && part.waypoints.length > 0) {
            const dpLine = [part.waypoints[part.waypoints.length - 1].coord, ...part.departurePoints, part.homePosition];
            L.polyline(dpLine.map((c) => [c.lat, c.lon]), {
              color: '#22c55e',
              weight: 2.0,
              dashArray: '4 6',
              opacity: 0.72,
            }).addTo(layers.route);
          }
        }
      } else {
        const covColor = activePart ? activePart.color : '#facc15';
        const homePt = activePart ? activePart.homePosition : state.homePosition;
        if (homePt && (activePart || state.options.routeApproach) && displayRes.approachPoints.length >= 1 && displayRes.waypoints.length > 0) {
          const apLine = activePart
            ? [homePt, ...displayRes.approachPoints, displayRes.waypoints[0].coord]
            : displayRes.approachPoints;
          if (apLine.length >= 2) {
            L.polyline(
              apLine.map((c) => [c.lat, c.lon]),
              { color: '#22c55e', weight: 2.8, dashArray: '7 5', opacity: 0.9 }
            ).addTo(layers.route);
          }
        }

        for (const seg of displayRes.transitSegments) {
          L.polyline(
            [
              [seg[0].lat, seg[0].lon],
              [seg[1].lat, seg[1].lon],
            ],
            { color: '#38bdf8', weight: 2.8, dashArray: '6 5', opacity: 0.95 }
          ).addTo(layers.route);
        }

        for (const seg of displayRes.coverageSegments) {
          L.polyline(
            [
              [seg[0].lat, seg[0].lon],
              [seg[1].lat, seg[1].lon],
            ],
            { color: covColor, weight: 3.6, opacity: 1 }
          ).addTo(layers.route);
        }

        if (homePt && (activePart || state.options.routeReturn) && displayRes.departurePoints.length >= 1 && displayRes.waypoints.length > 0) {
          const dpLine = activePart
            ? [displayRes.waypoints[displayRes.waypoints.length - 1].coord, ...displayRes.departurePoints, homePt]
            : displayRes.departurePoints;
          if (dpLine.length >= 2) {
            L.polyline(
              dpLine.map((c) => [c.lat, c.lon]),
              { color: '#22c55e', weight: 2.4, dashArray: '4 6', opacity: 0.85 }
            ).addTo(layers.route);
          }
        }
      }

      if (state.options.showWaypoints) {
        const wpsToDraw = displayRes.waypoints;
        const step = wpsToDraw.length > 260 ? Math.ceil(wpsToDraw.length / 260) : 1;
        const labels = [];
        const gap = matchMedia('(max-width: 900px)').matches ? 38 : 29;
        for (let i = 0; i < wpsToDraw.length; i += step) {
          const wp = wpsToDraw[i];
          const pos = map.latLngToLayerPoint([wp.coord.lat, wp.coord.lon]);
          if (labels.some(p => p.distanceTo(pos) < gap)) continue;
          labels.push(pos);
          const extraClass =
            wp.coordType === P.CoordType.Interior
              ? 'wp-detour'
              : wp.coordType === P.CoordType.Turnaround
              ? 'wp-turnaround'
              : '';
          const icon = L.divIcon({
            className: '',
            html: `<div class="wp-badge ${extraClass}">${wp.seq}</div>`,
            iconSize: [22, 22],
            iconAnchor: [11, 11],
          });
          L.marker([wp.coord.lat, wp.coord.lon], { icon, interactive: true })
            .bindTooltip(`WP ${wp.seq} — ${P.coordTypeLabel(wp.coordType, state.lang)}`)
            .addTo(layers.waypoints);
        }
      }
    }

    renderHandles();
  }

  function renderHandles() {
    layers.handles.clearLayers();
    if (state.mode !== 'select') return;
    const dict = t();

    const makeIcon = (cls, size = 12) =>
      L.divIcon({ className: '', html: `<div class="${cls}"></div>`, iconSize: [size, size], iconAnchor: [size / 2, size / 2] });

    for (const [index, ring] of state.options.additionalPolygons.entries()) {
      ring.forEach((point, i) => {
        const marker = L.marker([point.lat, point.lon], {
          draggable: true, icon: makeIcon('vertex-handle', 16), zIndexOffset: 500,
        }).bindTooltip('#' + (index + 2) + ' · ' + (i + 1)).addTo(layers.handles);
        marker.on('drag', () => {
          deactivateAutoOptimize();
          const p = marker.getLatLng();
          ring[i] = { lat: p.lat, lon: p.lng };
          recomputeAndRenderLight();
        });
        marker.on('dragend', () => recomputeAndRender());
      });
    }
    if (state.surveyPolygon.length >= 3) {
      ensureVertexOffsetsAligned();
      const poly = state.surveyPolygon;
      for (let i = 0; i < poly.length; ++i) {
        const isStart = state.options.startVertexIndex === i;
        const isSelected = state.selectedVertexIndex === i;
        const offset = Number(state.vertexOffsets[i]) || 0;
        const classes = ['vertex-handle'];
        if (isStart) classes.push('vertex-start');
        if (isSelected) classes.push('vertex-selected');
        if (Math.abs(offset) > 1e-6) classes.push('vertex-has-offset');

        const cornerIcon = L.divIcon({
          className: '',
          html: `<div class="${classes.join(' ')}">${i + 1}</div>`,
          iconSize: [20, 20],
          iconAnchor: [10, 10],
        });

        const marker = L.marker([poly[i].lat, poly[i].lon], {
          draggable: true,
          icon: cornerIcon,
          zIndexOffset: isSelected ? 680 : isStart ? 620 : 500,
        })
          .bindTooltip(dict.cornerTooltip(i + 1, offset, isStart))
          .addTo(layers.handles);

        let wasDragged = false;
        marker.on('dragstart', () => {
          wasDragged = false;
          if (sim.running) pauseSim();
        });
        marker.on('drag', (e) => {
          wasDragged = true;
          deactivateAutoOptimize();
          const ll = e.target.getLatLng();
          poly[i] = { lat: ll.lat, lon: ll.lng };
          recomputeAndRenderLight();
        });
        marker.on('dragend', () => {
          recomputeAndRender();
          setTimeout(() => {
            wasDragged = false;
          }, 50);
        });
        marker.on('click', (e) => {
          L.DomEvent.stopPropagation(e);
          if (wasDragged) return;
          state.selectedObstacleId = null;
          state.selectedVertexIndex = i;
          if (state.options.startVertexIndex !== i) {
            deactivateAutoOptimize();
            state.options.startVertexIndex = i;
            announce(dict.annCornerSelected(i + 1));
          }
          recomputeAndRender();
        });
        marker.on('contextmenu', (e) => {
          L.DomEvent.stopPropagation(e);
          if (poly.length > 3) {
            deactivateAutoOptimize();
            poly.splice(i, 1);
            state.vertexOffsets.splice(i, 1);
            if (state.selectedVertexIndex === i) state.selectedVertexIndex = null;
            else if (state.selectedVertexIndex !== null && state.selectedVertexIndex > i) state.selectedVertexIndex--;
            if (state.options.startVertexIndex === i) state.options.startVertexIndex = null;
            else if (state.options.startVertexIndex !== null && state.options.startVertexIndex > i) {
              state.options.startVertexIndex--;
            }
            recomputeAndRender();
          }
        });

        const next = poly[(i + 1) % poly.length];
        const mid = { lat: (poly[i].lat + next.lat) * 0.5, lon: (poly[i].lon + next.lon) * 0.5 };
        const midMarker = L.marker([mid.lat, mid.lon], {
          icon: makeIcon('vertex-handle vertex-midpoint', 9),
          zIndexOffset: 400,
        })
          .bindTooltip(dict.midpointTooltip)
          .addTo(layers.handles);
        midMarker.on('click', (e) => {
          L.DomEvent.stopPropagation(e);
          deactivateAutoOptimize();
          poly.splice(i + 1, 0, mid);
          state.vertexOffsets.splice(i + 1, 0, 0);
          if (state.selectedVertexIndex !== null && state.selectedVertexIndex > i) state.selectedVertexIndex++;
          if (state.options.startVertexIndex !== null && state.options.startVertexIndex > i) {
            state.options.startVertexIndex++;
          }
          recomputeAndRender();
        });
      }
    }

    for (const obs of state.obstacles) {
      const label = obstacleDisplayName(obs);
      if (obs.type === 'polygon') {
        // Centroid drag handle to move the entire polygon obstacle (touch & mouse friendly)
        if (obs.vertices.length >= 3) {
          let sumLat = 0;
          let sumLon = 0;
          for (const v of obs.vertices) {
            sumLat += v.lat;
            sumLon += v.lon;
          }
          const centroid = { lat: sumLat / obs.vertices.length, lon: sumLon / obs.vertices.length };
          let moveStart = null;
          let origVerts = null;
          const moveIcon = L.divIcon({
            className: '',
            html: '<div class="poly-move-handle" aria-hidden="true">✥</div>',
            iconSize: [22, 22],
            iconAnchor: [11, 11],
          });
          const moveMarker = L.marker([centroid.lat, centroid.lon], {
            draggable: true,
            icon: moveIcon,
            zIndexOffset: 640,
          })
            .bindTooltip(dict.polyMoveHandleTooltip(label))
            .addTo(layers.handles);

          moveMarker.on('dragstart', (e) => {
            if (sim.running) pauseSim();
            state.selectedObstacleId = obs.id;
            el.mapContainer.classList.add('dragging-obstacle');
            moveStart = e.target.getLatLng();
            origVerts = obs.vertices.map((v) => ({ lat: v.lat, lon: v.lon }));
          });
          moveMarker.on('drag', (e) => {
            if (!moveStart || !origVerts) return;
            deactivateAutoOptimize();
            const ll = e.target.getLatLng();
            const dLat = ll.lat - moveStart.lat;
            const dLon = ll.lng - moveStart.lng;
            obs.vertices = origVerts.map((v) => ({ lat: v.lat + dLat, lon: v.lon + dLon }));
            recomputeAndRenderLight();
          });
          moveMarker.on('dragend', () => {
            moveStart = null;
            origVerts = null;
            el.mapContainer.classList.remove('dragging-obstacle');
            recomputeAndRender();
          });
        }

        for (let i = 0; i < obs.vertices.length; ++i) {
          const m = L.marker([obs.vertices[i].lat, obs.vertices[i].lon], {
            draggable: true,
            icon: makeIcon('vertex-handle vertex-obstacle', 12),
            zIndexOffset: 600,
          }).addTo(layers.handles);
          m.on('dragstart', () => {
            if (sim.running) pauseSim();
            state.selectedObstacleId = obs.id;
          });
          m.on('drag', (e) => {
            deactivateAutoOptimize();
            const ll = e.target.getLatLng();
            obs.vertices[i] = { lat: ll.lat, lon: ll.lng };
            recomputeAndRenderLight();
          });
          m.on('dragend', () => recomputeAndRender());
          m.on('contextmenu', (e) => {
            L.DomEvent.stopPropagation(e);
            if (obs.vertices.length > 3) {
              deactivateAutoOptimize();
              obs.vertices.splice(i, 1);
              recomputeAndRender();
            }
          });
        }
      } else if (obs.type === 'circle') {
        const centerMarker = L.marker([obs.center.lat, obs.center.lon], {
          draggable: true,
          icon: makeIcon('circle-center-handle', 14),
          zIndexOffset: 650,
        })
          .bindTooltip(dict.circleMoveTooltip(label))
          .addTo(layers.handles);
        centerMarker.on('dragstart', () => {
          if (sim.running) pauseSim();
          state.selectedObstacleId = obs.id;
          el.mapContainer.classList.add('dragging-obstacle');
        });
        centerMarker.on('drag', (e) => {
          deactivateAutoOptimize();
          const ll = e.target.getLatLng();
          obs.center = { lat: ll.lat, lon: ll.lng };
          recomputeAndRenderLight();
        });
        centerMarker.on('dragend', () => {
          el.mapContainer.classList.remove('dragging-obstacle');
          recomputeAndRender();
        });

        const edgeCoord = P.geoAtDistanceAndAzimuth(obs.center, obs.radius, 90);
        const radiusMarker = L.marker([edgeCoord.lat, edgeCoord.lon], {
          draggable: true,
          icon: makeIcon('circle-radius-handle', 12),
          zIndexOffset: 660,
        })
          .bindTooltip(dict.circleRadiusTooltip(obs.radius))
          .addTo(layers.handles);
        radiusMarker.on('drag', (e) => {
          deactivateAutoOptimize();
          const ll = e.target.getLatLng();
          obs.radius = Math.max(2, Math.round(P.geoDistance(obs.center, { lat: ll.lat, lon: ll.lng })));
          recomputeAndRenderLight();
        });
        radiusMarker.on('dragend', () => recomputeAndRender());
      }
    }

    if (state.homePosition) {
      const homeIcon = L.divIcon({
        className: '',
        html: '<div class="home-marker">H</div>',
        iconSize: [28, 28],
        iconAnchor: [14, 14],
      });
      const hm = L.marker([state.homePosition.lat, state.homePosition.lon], {
        draggable: true,
        icon: homeIcon,
        zIndexOffset: 700,
      })
        .bindTooltip(dict.homeTooltip)
        .addTo(layers.handles);
      hm.on('drag', (e) => {
        deactivateAutoOptimize();
        const ll = e.target.getLatLng();
        state.homePosition = { lat: ll.lat, lon: ll.lng };
        recomputeAndRenderLight();
      });
      hm.on('dragend', () => recomputeAndRender());
      hm.on('contextmenu', (e) => {
        L.DomEvent.stopPropagation(e);
        deactivateAutoOptimize();
        state.homePosition = null;
        recomputeAndRender();
      });
    }
  }

  let rafPending = false;
  function recomputeAndRenderLight() {
    if (rafPending) return;
    rafPending = true;
    requestAnimationFrame(() => {
      rafPending = false;
      const result = P.planSurvey({
        surveyPolygon: state.surveyPolygon,
        obstacles: state.obstacles,
        options: {
          ...state.options,
          vertexOffsets: state.vertexOffsets,
          lang: state.lang,
          homePosition: state.homePosition,
        },
      });
      state.lastResult = result;

      layers.survey.clearLayers();
      layers.clearance.clearLayers();
      layers.obstacles.clearLayers();
      layers.route.clearLayers();
      layers.waypoints.clearLayers();
      clearSimMapOverlay();

      renderSurveyLayers(result);
      if (state.options.showClearance && result.expandedObstacleRingsGeo) {
        for (const ring of result.expandedObstacleRingsGeo) {
          if (ring.length >= 3) {
            L.polygon(ring.map((c) => [c.lat, c.lon]), {
              color: '#f59e0b',
              weight: 1.5,
              dashArray: '5 4',
              fillColor: '#f59e0b',
              fillOpacity: 0.1,
              interactive: false,
            }).addTo(layers.clearance);
          }
        }
      }
      for (const obs of state.obstacles) {
        const isSelected = obs.id === state.selectedObstacleId;
        const strokeColor = isSelected ? '#facc15' : obs.inclusion ? '#22c55e' : '#ef4444';
        if (obs.type === 'polygon' && obs.vertices.length >= 3) {
          L.polygon(obs.vertices.map((c) => [c.lat, c.lon]), {
            color: strokeColor,
            weight: isSelected ? 3.2 : 2.2,
            fillColor: obs.inclusion ? '#22c55e' : '#ef4444',
            fillOpacity: isSelected ? 0.44 : obs.inclusion ? 0.1 : 0.34,
            interactive: false,
          }).addTo(layers.obstacles);
        } else if (obs.type === 'circle' && obs.center && obs.radius > 0) {
          L.circle([obs.center.lat, obs.center.lon], {
            radius: obs.radius,
            color: strokeColor,
            weight: isSelected ? 3.2 : 2.2,
            fillColor: obs.inclusion ? '#22c55e' : '#ef4444',
            fillOpacity: isSelected ? 0.44 : obs.inclusion ? 0.1 : 0.34,
            interactive: false,
          }).addTo(layers.obstacles);
        }
      }
      if (result.ok && result.waypoints.length >= 2) {
        if (state.homePosition && state.options.routeApproach && result.approachPoints.length >= 2) {
          L.polyline(result.approachPoints.map((c) => [c.lat, c.lon]), {
            color: '#22c55e',
            weight: 2.8,
            dashArray: '7 5',
          }).addTo(layers.route);
        }
        for (const seg of result.transitSegments) {
          L.polyline([[seg[0].lat, seg[0].lon], [seg[1].lat, seg[1].lon]], {
            color: '#38bdf8',
            weight: 2.8,
            dashArray: '6 5',
          }).addTo(layers.route);
        }
        for (const seg of result.coverageSegments) {
          L.polyline([[seg[0].lat, seg[0].lon], [seg[1].lat, seg[1].lon]], {
            color: '#facc15',
            weight: 3.6,
          }).addTo(layers.route);
        }
        if (state.homePosition && state.options.routeReturn && result.departurePoints.length >= 2) {
          L.polyline(result.departurePoints.map((c) => [c.lat, c.lon]), {
            color: '#22c55e',
            weight: 2.4,
            dashArray: '4 6',
          }).addTo(layers.route);
        }
      }
      renderStats(result);
      updateExportState(result);
    });
  }

  // =========================================================================
  // Stats, Obstacle List & Export UI
  // =========================================================================

  function formatDist(m) {
    if (!Number.isFinite(m)) return '—';
    return m >= 1000 ? `${(m / 1000).toFixed(2)} km` : `${m.toFixed(1)} m`;
  }

  function formatDuration(sec) {
    if (!Number.isFinite(sec)) return '—';
    const mins = Math.floor(sec / 60);
    const rem = Math.round(sec % 60);
    return mins > 0 ? t().durationMinSec(mins, rem) : t().durationSec(rem);
  }

  function formatArea(sqM) {
    if (!Number.isFinite(sqM)) return '—';
    return sqM >= 10000 ? `${(sqM / 10000).toFixed(2)} ha` : `${Math.round(sqM)} m²`;
  }

  function renderStats(result) {
    if (!result.ok) {
      el.errorBox.hidden = false;
      el.errorBox.textContent = result.error;
      el.statTotalDist.textContent = '—';
      el.statSplitDist.textContent = '—';
      el.statCounts.textContent = '—';
      el.statAreaTime.textContent = '—';
      el.statOptBadge.hidden = true;
      return;
    }

    const dict = t();
    el.errorBox.hidden = true;
    const s = result.stats;
    el.statTotalDist.textContent = formatDist(s.totalDistance);
    el.statSplitDist.textContent = `${formatDist(s.coverageDistance)} / ${formatDist(s.transitDistance)}`;
    el.statCounts.textContent = dict.statCountsVal(s.transectCount, s.waypointCount);
    el.statAreaTime.textContent = `${formatArea(s.effectiveAreaSqM)} · ${formatDuration(s.estimatedTimeSeconds)}`;

    if (s.savedBy2Opt > 1) {
      el.statOptBadge.hidden = false;
      el.statOptBadge.textContent = dict.optSavings(formatDist(s.savedBy2Opt), s.savedBy2OptPercent.toFixed(1));
    } else {
      el.statOptBadge.hidden = true;
    }
  }

  function renderObstacleList() {
    const dict = t();
    el.obstacleCount.textContent = String(state.obstacles.length);
    el.obstacleEmpty.hidden = state.obstacles.length > 0;
    el.obstacleList.innerHTML = '';

    state.obstacles.forEach((obs) => {
      const label = obstacleDisplayName(obs);
      const li = document.createElement('li');
      li.className = obs.id === state.selectedObstacleId ? 'obstacle-item selected' : 'obstacle-item';
      li.addEventListener('click', (ev) => {
        if (ev.target && ev.target.closest('button, input')) return;
        state.selectedObstacleId = obs.id;
        if (state.lastResult) renderMap(state.lastResult);
        renderObstacleList();
      });

      const top = document.createElement('div');
      top.className = 'obstacle-item-top';

      const title = document.createElement('span');
      title.className = 'obstacle-title';
      const dot = document.createElement('i');
      dot.className = 'obs-dot';
      const nameText = document.createElement('span');
      nameText.textContent =
        obs.type === 'circle' ? `${label} (${obs.radius} m)` : `${label} (${dict.verticesCount(obs.vertices.length)})`;
      title.append(dot, nameText);

      const actions = document.createElement('div');
      actions.className = 'obstacle-actions';

      const delBtn = document.createElement('button');
      delBtn.type = 'button';
      delBtn.className = 'tiny-btn';
      delBtn.textContent = dict.deleteBtn;
      delBtn.setAttribute('aria-label', dict.deleteObsAria(label));
      delBtn.addEventListener('click', () => {
        deactivateAutoOptimize();
        state.obstacles = state.obstacles.filter((o) => o.id !== obs.id);
        if (state.selectedObstacleId === obs.id) state.selectedObstacleId = null;
        announce(dict.annObsDeleted(label));
        recomputeAndRender();
      });
      actions.append(delBtn);

      top.append(title, actions);
      li.append(top);

      if (obs.type === 'circle') {
        const radiusRow = document.createElement('div');
        radiusRow.className = 'obstacle-radius-row';
        const lbl = document.createElement('label');
        lbl.textContent = dict.radiusLabel;
        const slider = document.createElement('input');
        slider.type = 'range';
        slider.min = '2';
        slider.max = '100';
        slider.step = '1';
        slider.value = String(obs.radius);
        slider.setAttribute('aria-label', dict.radiusAria(label));
        const valSpan = document.createElement('span');
        valSpan.textContent = `${obs.radius} m`;

        slider.addEventListener('input', () => {
          deactivateAutoOptimize();
          obs.radius = Number(slider.value);
          valSpan.textContent = `${obs.radius} m`;
          nameText.textContent = `${label} (${obs.radius} m)`;
          recomputeAndRenderLight();
        });
        slider.addEventListener('change', () => recomputeAndRender());

        radiusRow.append(lbl, slider, valSpan);
        li.append(radiusRow);
      }

      el.obstacleList.append(li);
    });
  }

  const coverageLayer = L.layerGroup().addTo(map);
  const coveragePanel = document.querySelector('#coverage-panel');
  const heat = document.querySelector('#coverage-show');
  const frames = document.querySelector('#coverage-frames');
  const coverageStats = document.querySelector('#coverage-stats');
  const improve = document.querySelector('#coverage-improve');
  const checks = document.querySelector('#mission-checks');
  let analysis = null;

  function renderCoverage() {
    coverageLayer.clearLayers();
    improve.disabled = true;
    coverageStats.textContent = '';
    analysis = null;
    if (!state.lastResult?.ok || !(coveragePanel.open || heat.checked || frames.checked)) return;
    const result = getActiveBatteryPart()?.result || state.lastResult;
    const fp = updateCameraReadout();
    analysis = P.analyzeCoverage(result, state.options, fp);
    if (!analysis) {
      coverageStats.textContent = t().coverageUnavailable;
      return;
    }
    const { rows, cols, hits, bounds, shots, coveragePercent, missedAreaSqM, cellSizeM } = analysis;
    coverageStats.textContent = interp(t().coverageValues, {
      pct: coveragePercent.toFixed(2), area: missedAreaSqM.toFixed(1), count: shots.length,
      cell: cellSizeM.toFixed(2), gsd: fp.gsdCmPerPx.toFixed(2),
    });
    improve.disabled = !!getActiveBatteryPart() || missedAreaSqM === 0;
    if (heat.checked) {
      const canvas = document.createElement('canvas');
      canvas.width = cols;
      canvas.height = rows;
      const ctx = canvas.getContext('2d');
      const pixels = ctx.createImageData(cols, rows);
      hits.forEach((n, i) => {
        if (n >= 0) pixels.data.set(n === 0 ? [255,35,60,255] : n === 1 ? [255,195,0,230] :
          n < 10 ? [38,210,110,210] : [25,110,255,210], i * 4);
      });
      ctx.putImageData(pixels, 0, 0);
      L.imageOverlay(canvas.toDataURL(), bounds.map(p => [p.lat, p.lon]), {
        opacity: .76, className: 'coverage-raster', interactive: false,
      }).addTo(coverageLayer);
    }
    if (frames.checked) {
      const stride = Math.max(1, Math.ceil(shots.length / 500));
      if (stride > 1) coverageStats.textContent += ' · ' + interp(t().coverageStride, { n: stride });
      for (let i = 0; i < shots.length; i += stride) {
        L.polygon(shots[i].corners.map(p => [p.lat, p.lon]), {
          weight: 1, color: '#06d6ff', fill: false, opacity: .62, interactive: false, className: 'photo-frame',
        }).addTo(coverageLayer);
      }
    }
  }
  coveragePanel.addEventListener('toggle', renderCoverage);
  for (const input of [heat, frames, el.selCameraPreset, el.numFrontOverlap, el.numSideOverlap,
    el.numCamSw, el.numCamSh, el.numCamFl, el.numCamIw]) input.addEventListener('change', renderCoverage);

  improve.addEventListener('click', () => {
    if (!analysis || getActiveBatteryPart()) return;
    const fp = updateCameraReadout();
    let best = analysis.missedAreaSqM;
    let chosen;
    for (const factor of [1, .8, .6]) {
      const options = { ...state.options, vertexOffsets: state.vertexOffsets, homePosition: state.homePosition,
        spacing: Math.max(2, Math.floor(Math.min(fp.spacing, state.options.spacing) * factor * 10) / 10),
        triggerDistance: Math.max(1, Math.min(fp.triggerDistance, state.options.triggerDistance)) };
      const input = { surveyPolygon: state.surveyPolygon, obstacles: state.obstacles, options };
      const result = P.planSurvey(input);
      if (!P.validateMission({ ...input, result }).ok) continue;
      const next = P.analyzeCoverage(result, options, fp);
      if (next && next.missedAreaSqM < best) {
        chosen = options;
        best = next.missedAreaSqM;
        if (best === 0) break;
      }
    }
    if (!chosen) {
      coverageStats.textContent += ' · ' + t().coverageUnchanged;
      return;
    }
    deactivateAutoOptimize();
    state.options.spacing = chosen.spacing;
    state.options.triggerDistance = chosen.triggerDistance;
    el.numTrigger.value = chosen.triggerDistance;
    syncControlsFromOptions();
    recomputeAndRender();
  });

  function validateExport(result) {
    const options = { ...state.options, homePosition: state.homePosition };
    const input = { surveyPolygon: state.surveyPolygon, obstacles: state.obstacles, options };
    const report = P.validateMission({ ...input, result });
    for (const part of state.battery.splitResult?.missions || []) {
      const sub = P.validateMission({ ...input, result: part.result, options: {
        ...options, homePosition: part.homePosition, routeApproach: true, routeReturn: true,
      } });
      report.errors.push(...sub.errors);
    }
    const messages = [...new Set([...report.errors, ...report.warnings])];
    checks.textContent = messages.map(k => t()[k]).join(' ') || t().validationPassed;
    checks.dataset.level = report.errors.length ? 'error' : report.warnings.length ? 'warning' : 'ok';
    return report.errors.length === 0;
  }

  function updateExportState(result) {
    renderCoverage();
    const valid = validateExport(result);
    const failedSplit = state.battery.enabled && !state.battery.splitResult?.ok;
    const disabled = !valid || !result || !result.ok || result.waypoints.length < 2 || failedSplit;
    if (failedSplit) {
      checks.textContent = (state.battery.splitResult?.error || t().batteryExceeded);
      checks.dataset.level = 'error';
    }
    if (failedSplit && result?.ok) {
      el.errorBox.hidden = false;
      el.errorBox.textContent = (state.battery.splitResult?.error || t().batteryExceeded);
    }
    el.btnExportPlan.textContent = state.battery.splitResult?.batteryCount > 1 && !getActiveBatteryPart()
      ? 'QGC .plan (ZIP)' : t().btnExportPlan;
    [el.btnExportKml, el.btnExportPlan, el.btnExportKmz, el.btnExportGeojson].forEach((btn) => {
      if (btn) btn.setAttribute('aria-disabled', disabled ? 'true' : 'false');
    });
  }

  function fitToMission() {
    const pts = [...state.surveyPolygon, ...state.options.additionalPolygons.flat()];
    if (state.homePosition) pts.push(state.homePosition);
    for (const obs of state.obstacles) {
      if (obs.type === 'polygon') pts.push(...obs.vertices);
      else if (obs.type === 'circle' && obs.center) pts.push(obs.center);
    }
    if (pts.length === 0) return;
    const bounds = L.latLngBounds(pts.map((c) => [c.lat, c.lon]));
    map.fitBounds(bounds.pad(0.18));
  }

  function downloadBlob(content, filename, mimeType) {
    const blob = new Blob([content], { type: mimeType });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }

  function sanitizeFilename(raw) {
    const clean = String(raw || '')
      .trim()
      .replace(/[^a-zA-Z0-9_\-ğüşıöçĞÜŞİÖÇ ]+/g, '')
      .replace(/\s+/g, '-');
    return clean || t().defaultMissionName;
  }

  // Anonymous, cookieless usage counter via GoatCounter (never sends coordinates, polygons, or user data).
  function trackEvent(eventName, title) {
    try {
      if (window.goatcounter && typeof window.goatcounter.count === 'function') {
        window.goatcounter.count({
          path: eventName,
          title: title || eventName,
          event: true,
        });
      }
    } catch {
      // Fail silently when offline or when blocked by privacy extensions.
    }
  }

  // =========================================================================
  // Flight / Drive Simulation Controller
  // =========================================================================

  const SIM_PHASE_COLORS = {
    coverage: '#fde047',
    detour: '#38bdf8',
    turnaround: '#c084fc',
    approach: '#4ade80',
    return: '#4ade80',
    hover: '#fb923c',
  };

  function phaseLabel(phase) {
    const dict = t();
    switch (phase) {
      case 'approach':
        return dict.simPhaseApproach;
      case 'coverage':
        return dict.simPhaseCoverage;
      case 'detour':
        return dict.simPhaseDetour;
      case 'turnaround':
        return dict.simPhaseTurnaround;
      case 'return':
        return dict.simPhaseReturn;
      case 'hover':
        return dict.simPhaseHover;
      case 'done':
        return dict.simPhaseDone;
      default:
        return dict.simPhaseReady;
    }
  }

  function clearSimMapOverlay() {
    layers.simTrail.clearLayers();
    layers.simVehicle.clearLayers();
  }

  function updateSimControlsUI(sample = null) {
    const dict = t();
    const hasTrack = Boolean(sim.track && sim.track.legs.length > 0);
    [el.btnSimPlay, el.btnSimPrev, el.btnSimNext, el.btnSimStop].forEach((btn) => {
      btn.setAttribute('aria-disabled', hasTrack ? 'false' : 'true');
    });
    el.simScrubber.disabled = !hasTrack;

    if (el.mapHudBottom) {
      el.mapHudBottom.classList.toggle('sim-active', Boolean(sim.active));
    }

    const atEnd = hasTrack && sim.active && sim.elapsedSec >= sim.track.totalTime - 1e-4;
    el.iconSimPlay.hidden = sim.running;
    el.iconSimPause.hidden = !sim.running;
    if (sim.running) {
      el.simPlayLabel.textContent = dict.simPause;
    } else if (atEnd) {
      el.simPlayLabel.textContent = dict.simReplay;
    } else if (sim.active && sim.elapsedSec > 0) {
      el.simPlayLabel.textContent = dict.simResume;
    } else {
      el.simPlayLabel.textContent = dict.simPlay;
    }

    if (!hasTrack) {
      el.simPhaseBadge.dataset.phase = 'idle';
      el.simPhaseBadge.textContent = dict.simPhaseReady;
      el.simLegText.textContent = '—';
      el.simMetaText.textContent = '0.0 m · 0°';
      el.simScrubber.value = '0';
      el.simPercent.textContent = '0%';
      return;
    }

    if (!sim.active || !sample) {
      el.simPhaseBadge.dataset.phase = 'idle';
      el.simPhaseBadge.textContent = dict.simPhaseReady;
      const firstLeg = sim.track.legs[0];
      el.simLegText.textContent = `${firstLeg.from.label} → ${firstLeg.to.label}`;
      el.simMetaText.textContent = `0.0 / ${formatDist(sim.track.totalDistance)}`;
      el.simScrubber.value = '0';
      el.simPercent.textContent = '0%';
      return;
    }

    const displayPhase = atEnd ? 'done' : sample.phase;
    el.simPhaseBadge.dataset.phase = displayPhase;
    el.simPhaseBadge.textContent = phaseLabel(displayPhase);
    el.simLegText.textContent = sample.holding
      ? `${sample.fromPoint.label}`
      : `${sample.fromPoint.label} → ${sample.toPoint.label}`;
    el.simMetaText.textContent = `${formatDist(sample.traveledDistance)} / ${formatDist(sim.track.totalDistance)} · ${Math.round(sample.bearing)}°`;
    const pct = Math.round(sample.progress * 100);
    el.simScrubber.value = String(Math.round(sample.progress * 1000));
    el.simPercent.textContent = `${pct}%`;
  }

  function renderSimFrame(sample) {
    clearSimMapOverlay();
    if (!sim.track || !sample) return;

    // 1. Completed legs trail
    for (let i = 0; i < sample.legIndex; ++i) {
      const leg = sim.track.legs[i];
      L.polyline(
        [
          [leg.from.coord.lat, leg.from.coord.lon],
          [leg.to.coord.lat, leg.to.coord.lon],
        ],
        {
          color: SIM_PHASE_COLORS[leg.phase] || '#fde047',
          weight: leg.phase === 'coverage' ? 5.2 : 4.2,
          opacity: 0.95,
          interactive: false,
        }
      ).addTo(layers.simTrail);
    }

    // 2. Active leg: remaining highlight + traveled portion
    const leg = sample.leg;
    if (leg) {
      // Bright dashed guide to next waypoint
      L.polyline(
        [
          [sample.coord.lat, sample.coord.lon],
          [leg.to.coord.lat, leg.to.coord.lon],
        ],
        {
          color: '#ffffff',
          weight: 3,
          dashArray: '5 6',
          opacity: 0.85,
          interactive: false,
        }
      ).addTo(layers.simTrail);

      // Traveled portion of active leg
      if (sample.legProgress > 0) {
        L.polyline(
          [
            [leg.from.coord.lat, leg.from.coord.lon],
            [sample.coord.lat, sample.coord.lon],
          ],
          {
            color: SIM_PHASE_COLORS[leg.phase] || '#fde047',
            weight: leg.phase === 'coverage' ? 5.2 : 4.2,
            opacity: 1,
            interactive: false,
          }
        ).addTo(layers.simTrail);
      }

      // 3. Pulsing target halo around upcoming waypoint
      const targetIcon = L.divIcon({
        className: '',
        html: '<div class="sim-target-ring"></div>',
        iconSize: [32, 32],
        iconAnchor: [16, 16],
      });
      L.marker([sample.toPoint.coord.lat, sample.toPoint.coord.lon], {
        icon: targetIcon,
        interactive: false,
        zIndexOffset: 900,
      }).addTo(layers.simVehicle);
    }

    // 4. Rotated vehicle marker with heading arrow
    const angle = sample.bearing;
    const vehicleIcon = L.divIcon({
      className: '',
      html: `<div class="sim-vehicle-wrap" data-phase="${sample.phase}">
        <div class="sim-vehicle-aura"></div>
        <svg class="sim-vehicle-svg" style="transform: rotate(${angle.toFixed(1)}deg)" viewBox="0 0 28 28" width="24" height="24" aria-hidden="true">
          <path d="M14 2 L24 23 L14 18 L4 23 Z" fill="#ffffff" stroke="#0b111b" stroke-width="2" stroke-linejoin="round"/>
        </svg>
      </div>`,
      iconSize: [38, 38],
      iconAnchor: [19, 19],
    });
    L.marker([sample.coord.lat, sample.coord.lon], {
      icon: vehicleIcon,
      interactive: false,
      zIndexOffset: 1000,
    }).addTo(layers.simVehicle);

    if (sim.followVehicle) {
      map.panTo([sample.coord.lat, sample.coord.lon], { animate: false });
    }

    updateSimControlsUI(sample);
  }

  function simTick(nowMs) {
    if (!sim.running || !sim.track) return;
    const dt = sim.lastFrameMs ? Math.min(0.1, (nowMs - sim.lastFrameMs) / 1000) : 0;
    sim.lastFrameMs = nowMs;
    sim.elapsedSec = Math.min(sim.track.totalTime, sim.elapsedSec + dt * sim.speedMultiplier);

    const sample = P.sampleSimulationTrack(sim.track, sim.elapsedSec);
    renderSimFrame(sample);

    if (sim.elapsedSec >= sim.track.totalTime - 1e-4) {
      sim.running = false;
      sim.rafId = null;
      updateSimControlsUI(sample);
      return;
    }
    sim.rafId = requestAnimationFrame(simTick);
  }

  function startSim() {
    if (!sim.track || sim.track.legs.length === 0) return;
    if (sim.elapsedSec >= sim.track.totalTime - 1e-4) {
      sim.elapsedSec = 0;
    }
    sim.active = true;
    sim.running = true;
    sim.lastFrameMs = 0;
    if (window.matchMedia('(max-width: 900px)').matches && !el.controlPanel.classList.contains('collapsed')) {
      setSidebarCollapsed(true);
    }
    const sample = P.sampleSimulationTrack(sim.track, sim.elapsedSec);
    renderSimFrame(sample);
    sim.rafId = requestAnimationFrame(simTick);
  }

  function pauseSim() {
    sim.running = false;
    if (sim.rafId) {
      cancelAnimationFrame(sim.rafId);
      sim.rafId = null;
    }
    const sample = sim.active && sim.track ? P.sampleSimulationTrack(sim.track, sim.elapsedSec) : null;
    updateSimControlsUI(sample);
  }

  function stopSim() {
    sim.running = false;
    sim.active = false;
    sim.elapsedSec = 0;
    if (sim.rafId) {
      cancelAnimationFrame(sim.rafId);
      sim.rafId = null;
    }
    clearSimMapOverlay();
    updateSimControlsUI(null);
  }

  function stepSimWaypoint(delta) {
    if (!sim.track || sim.track.points.length < 2) return;
    pauseSim();
    sim.active = true;
    const pts = sim.track.points;
    let targetTime = 0;
    if (delta > 0) {
      const nextPt = pts.find((p) => p.arrivalTime > sim.elapsedSec + 1e-3);
      targetTime = nextPt ? nextPt.arrivalTime : sim.track.totalTime;
    } else {
      let prevPt = pts[0];
      for (let i = 0; i < pts.length; ++i) {
        if (pts[i].arrivalTime < sim.elapsedSec - 1e-3) {
          prevPt = pts[i];
        } else {
          break;
        }
      }
      targetTime = prevPt.arrivalTime;
    }
    sim.elapsedSec = targetTime;
    const sample = P.sampleSimulationTrack(sim.track, sim.elapsedSec);
    renderSimFrame(sample);
  }

  function syncSimulationTrack(result) {
    const wasRunning = sim.running;
    if (wasRunning) pauseSim();
    sim.track = P.buildSimulationTrack(result, {
      ...state.options,
      homePosition: state.homePosition,
    });
    if (!sim.track) {
      stopSim();
      return;
    }
    if (sim.active) {
      sim.elapsedSec = Math.max(0, Math.min(sim.track.totalTime, sim.elapsedSec));
      const sample = P.sampleSimulationTrack(sim.track, sim.elapsedSec);
      renderSimFrame(sample);
    } else {
      clearSimMapOverlay();
      updateSimControlsUI(null);
    }
  }

  el.btnSimPlay.addEventListener('click', () => {
    if (el.btnSimPlay.getAttribute('aria-disabled') === 'true') return;
    if (sim.running) pauseSim();
    else startSim();
  });

  el.btnSimStop.addEventListener('click', () => {
    if (el.btnSimStop.getAttribute('aria-disabled') === 'true') return;
    stopSim();
  });

  el.btnSimPrev.addEventListener('click', () => {
    if (el.btnSimPrev.getAttribute('aria-disabled') === 'true') return;
    stepSimWaypoint(-1);
  });

  el.btnSimNext.addEventListener('click', () => {
    if (el.btnSimNext.getAttribute('aria-disabled') === 'true') return;
    stepSimWaypoint(1);
  });

  el.simSpeedBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      sim.speedMultiplier = Number(btn.dataset.simSpeed) || 5;
      el.simSpeedBtns.forEach((b) =>
        b.setAttribute('aria-pressed', Number(b.dataset.simSpeed) === sim.speedMultiplier ? 'true' : 'false')
      );
    });
  });

  el.chkSimFollow.addEventListener('change', () => {
    sim.followVehicle = el.chkSimFollow.checked;
  });

  el.simScrubber.addEventListener('input', () => {
    if (!sim.track) return;
    const raw = Number(el.simScrubber.value);
    pauseSim();
    sim.active = true;
    sim.elapsedSec = (raw / 1000) * sim.track.totalTime;
    const sample = P.sampleSimulationTrack(sim.track, sim.elapsedSec);
    renderSimFrame(sample);
  });

  // =========================================================================
  // Control Event Wiring
  // =========================================================================

  function bindRangePair(rangeEl, numEl, optionKey) {
    const apply = (val) => {
      const n = Math.max(Number(numEl.min), Math.min(Number(numEl.max), Number(val)));
      if (!Number.isFinite(n)) return;
      deactivateAutoOptimize();
      state.options[optionKey] = n;
      rangeEl.value = String(n);
      numEl.value = String(n);
      recomputeAndRender();
    };
    rangeEl.addEventListener('input', () => apply(rangeEl.value));
    numEl.addEventListener('change', () => apply(numEl.value));
  }

  bindRangePair(el.inputAngle, el.numAngle, 'gridAngle');
  bindRangePair(el.inputSpacing, el.numSpacing, 'spacing');
  bindRangePair(el.inputClearance, el.numClearance, 'clearance');
  bindRangePair(el.inputBoundaryInset, el.numBoundaryInset, 'boundaryInset');
  bindRangePair(el.inputTurnaround, el.numTurnaround, 'turnaroundDistance');
  bindRangePair(el.inputAltitude, el.numAltitude, 'altitude');

  function applySelectedCornerOffset(val) {
    const idx = state.selectedVertexIndex;
    if (idx === null || idx < 0 || idx >= state.surveyPolygon.length) return;
    const n = Number(val);
    if (!Number.isFinite(n)) return;
    deactivateAutoOptimize();
    ensureVertexOffsetsAligned();
    state.vertexOffsets[idx] = Math.max(-50, Math.min(80, n));
    el.inputCornerOffset.value = String(Math.max(-25, Math.min(30, state.vertexOffsets[idx])));
    el.numCornerOffset.value = String(state.vertexOffsets[idx]);
    recomputeAndRender();
  }

  el.inputCornerOffset.addEventListener('input', () => applySelectedCornerOffset(el.inputCornerOffset.value));
  el.numCornerOffset.addEventListener('change', () => applySelectedCornerOffset(el.numCornerOffset.value));

  el.cornerDeltaBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      const idx = state.selectedVertexIndex;
      if (idx === null) return;
      const delta = Number(btn.dataset.cornerDelta) || 0;
      applySelectedCornerOffset((Number(state.vertexOffsets[idx]) || 0) + delta);
    });
  });

  el.cornerResetOneBtn.addEventListener('click', () => applySelectedCornerOffset(0));

  el.btnCornersResetAll.addEventListener('click', () => {
    deactivateAutoOptimize();
    state.vertexOffsets = new Array(state.surveyPolygon.length).fill(0);
    announce(t().annCornersReset);
    recomputeAndRender();
  });

  el.btnCornerToggleStart.addEventListener('click', () => {
    const idx = state.selectedVertexIndex;
    if (idx === null || idx < 0 || idx >= state.surveyPolygon.length) return;
    if (state.options.startVertexIndex === idx) {
      clearStartCorner();
    } else {
      deactivateAutoOptimize();
      state.options.startVertexIndex = idx;
      announce(t().annCornerSelected(idx + 1));
      recomputeAndRender();
    }
  });

  el.btnClearStartCorner.addEventListener('click', () => clearStartCorner());

  el.btnAutoOptimize.addEventListener('click', () => {
    if (el.btnAutoOptimize.getAttribute('aria-disabled') === 'true') return;
    runAutoOptimize();
  });

  el.btnCornerClose.addEventListener('click', () => {
    state.selectedVertexIndex = null;
    updateCornerBanner();
    if (state.lastResult) renderMap(state.lastResult);
  });

  el.quickAngleBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      const ang = Number(btn.dataset.angle);
      deactivateAutoOptimize();
      state.options.gridAngle = ang;
      el.inputAngle.value = String(ang);
      el.numAngle.value = String(ang);
      recomputeAndRender();
    });
  });

  function setEntryPoint(entry) {
    deactivateAutoOptimize();
    state.options.entryPoint = entry;
    state.options.startVertexIndex = null;
    el.entryBtns.forEach((b) => b.setAttribute('aria-pressed', Number(b.dataset.entry) === entry ? 'true' : 'false'));
    recomputeAndRender();
  }

  el.entryBtns.forEach((btn) => {
    btn.addEventListener('click', () => setEntryPoint(Number(btn.dataset.entry)));
  });
  el.btnRotateEntry.addEventListener('click', () => setEntryPoint((state.options.entryPoint + 1) % 4));

  function bindCheckbox(chk, key, affectsRoute = true) {
    chk.addEventListener('change', () => {
      if (affectsRoute) deactivateAutoOptimize();
      state.options[key] = chk.checked;
      recomputeAndRender();
    });
  }
  bindCheckbox(el.chk2Opt, 'optimizeOrder', true);
  bindCheckbox(el.chkFreeEnds, 'freeEndpoints', true);
  bindCheckbox(el.chkRefly, 'refly90Degrees', true);
  bindCheckbox(el.chkAlternate, 'flyAlternateTransects', true);
  bindCheckbox(el.chkApproach, 'routeApproach', true);
  bindCheckbox(el.chkReturn, 'routeReturn', true);
  bindCheckbox(el.chkHover, 'hoverAndCapture', true);
  bindCheckbox(el.chkShowClearance, 'showClearance', false);
  bindCheckbox(el.chkShowWp, 'showWaypoints', false);

  el.numTrigger.addEventListener('change', () => {
    deactivateAutoOptimize();
    state.options.triggerDistance = Math.min(200, Math.max(1, Number(el.numTrigger.value) || 15));
    el.numTrigger.value = state.options.triggerDistance;
    recomputeAndRender();
  });
  el.numSpeed.addEventListener('change', () => {
    deactivateAutoOptimize();
    state.options.speed = Math.min(30, Math.max(0.5, Number(el.numSpeed.value) || 6));
    el.numSpeed.value = state.options.speed;
    recomputeAndRender();
  });

  el.toolButtons.forEach((btn) => {
    btn.addEventListener('click', () => setMode(btn.dataset.mode));
  });
  el.btnDrawUndo.addEventListener('click', () => {
    state.draftPoints.pop();
    updateDrawBanner();
    renderDraft(null);
  });
  el.btnDrawFinish.addEventListener('click', () => {
    if (el.btnDrawFinish.getAttribute('aria-disabled') === 'true') return;
    finishDraftPolygon();
  });
  el.btnDrawCancel.addEventListener('click', () => setMode('select'));
  el.btnFit.addEventListener('click', () => fitToMission());

  el.btnClearAll.addEventListener('click', () => {
    stopSim();
    deactivateAutoOptimize();
    resetAreas();
    state.surveyPolygon = [];
    state.vertexOffsets = [];
    state.selectedVertexIndex = null;
    state.selectedObstacleId = null;
    state.options.startVertexIndex = null;
    state.obstacles = [];
    state.homePosition = null;
    setMode('survey');
    recomputeAndRender();
    announce(t().annCleared);
  });

  el.basemapBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      const next = btn.dataset.basemap;
      if (next === activeBasemap) return;
      map.removeLayer(baseLayers[activeBasemap]);
      activeBasemap = next;
      baseLayers[activeBasemap].addTo(map);
      el.basemapBtns.forEach((b) => b.setAttribute('aria-pressed', b.dataset.basemap === next ? 'true' : 'false'));
    });
  });

  function syncControlsFromOptions() {
    el.inputAngle.value = el.numAngle.value = String(state.options.gridAngle);
    el.inputSpacing.value = el.numSpacing.value = String(state.options.spacing);
    el.inputClearance.value = el.numClearance.value = String(state.options.clearance);
    el.inputBoundaryInset.value = el.numBoundaryInset.value = String(state.options.boundaryInset || 0);
    el.inputTurnaround.value = el.numTurnaround.value = String(state.options.turnaroundDistance);
    el.inputAltitude.value = el.numAltitude.value = String(state.options.altitude);
    el.entryBtns.forEach((b) =>
      b.setAttribute(
        'aria-pressed',
        state.options.startVertexIndex === null && Number(b.dataset.entry) === state.options.entryPoint ? 'true' : 'false'
      )
    );
    el.chkRefly.checked = state.options.refly90Degrees;
    el.chk2Opt.checked = state.options.optimizeOrder;
    el.chkFreeEnds.checked = Boolean(state.options.freeEndpoints);
  }

  function loadPreset(name) {
    stopSim();
    deactivateAutoOptimize();
    state.selectedObstacleId = null;
    state.selectedVertexIndex = null;
    const preset = buildPreset(name);
    resetAreas();
    state.surveyPolygon = preset.surveyPolygon;
    state.vertexOffsets = new Array(state.surveyPolygon.length).fill(0);
    state.obstacles = preset.obstacles;
    state.homePosition = preset.homePosition;
    Object.assign(state.options, { boundaryInset: 0, startVertexIndex: null }, preset.options);
    syncControlsFromOptions();
    setMode('select');
    recomputeAndRender();
    fitToMission();
    announce(t().annPresetLoaded);
  }

  el.presetBtns.forEach((btn) => {
    btn.addEventListener('click', () => loadPreset(btn.dataset.preset));
  });

  el.kmlImport.addEventListener('change', async () => {
    const file = el.kmlImport.files && el.kmlImport.files[0];
    if (!file) return;
    const dict = t();
    try {
      const text = await file.text();
      const doc = new DOMParser().parseFromString(text, 'application/xml');
      if (doc.querySelector('parsererror')) throw new Error('Invalid XML');
      const polygons = [];
      const exclusions = [];
      const multi = document.querySelector('#kml-areas').checked;
      for (const node of doc.getElementsByTagNameNS('*', 'Polygon')) {
        let parent = node.parentElement;
        while (parent && parent.localName !== 'Placemark') parent = parent.parentElement;
        const role = parent?.querySelector('Data[name="surveyPlannerRole"] value')?.textContent.trim();
        if (role === 'preview') continue;
        const rings = P.parseKMLPolygons(new XMLSerializer().serializeToString(node));
        if (!rings.length) throw new Error('Invalid polygon');
        const [outer, ...holes] = rings;
        if (role === 'survey' || (role !== 'obstacle' && (!polygons.length || multi))) polygons.push(outer);
        else exclusions.push(outer);
        exclusions.push(...holes);
      }
      if (polygons.length === 0) {
        announce(dict.annKmlNoPoly);
        el.errorBox.hidden = false;
        el.errorBox.textContent = dict.annKmlNoPoly;
        return;
      }
      deactivateAutoOptimize();
      stopSim();
      state.homePosition = null;
      state.battery.selectedIndex = 0;
      resetAreas();
      state.surveyPolygon = polygons[0];
      state.options.additionalPolygons = polygons.slice(1);
      state.options.clipToBoundary = true;
      state.options.boundaryInset = 0;
      syncControlsFromOptions();
      state.vertexOffsets = new Array(state.surveyPolygon.length).fill(0);
      state.selectedVertexIndex = null;
      state.selectedObstacleId = null;
      state.options.startVertexIndex = null;
      state.obstacles = exclusions.map((verts, i) => ({
        id: nextObsId++,
        type: 'polygon',
        name: dict.kmlObstacleName(i + 1),
        vertices: verts,
        inclusion: false,
      }));
      el.inputMissionName.value = file.name.replace(/\.kml$/i, '');
      setMode('select');
      recomputeAndRender();
      fitToMission();
      announce(polygons.length === 1 ? dict.annKmlLoaded(state.obstacles.length) : interp(dict.areaCount, {count: polygons.length}));
      trackEvent('map-created', 'Survey Map Created (KML Import)');
    } catch {
      el.errorBox.hidden = false;
      el.errorBox.textContent = dict.annKmlReadError;
    } finally {
      el.kmlImport.value = '';
    }
  });

  el.btnExportKml.addEventListener('click', () => {
    if (el.btnExportKml.getAttribute('aria-disabled') === 'true') return;
    const activePart = getActiveBatteryPart();
    const targetRes = activePart ? activePart.result : state.lastResult;
    const suffix = activePart ? `-bat${activePart.index}` : '';
    const baseName = `${sanitizeFilename(el.inputMissionName.value)}${suffix}`;
    const kml = P.exportToKML({
      name: `${el.inputMissionName.value || t().appTitle}${suffix}`,
      surveyPolygon: state.surveyPolygon,
      obstacles: state.obstacles,
      options: { ...state.options, lang: state.lang, homePosition: state.homePosition },
      result: targetRes,
    });
    downloadBlob(kml, `${baseName}.kml`, 'application/vnd.google-earth.kml+xml;charset=utf-8');
    announce(t().annDownloaded(`${baseName}.kml`));
    trackEvent('export-kml', 'Download KML (.kml)');
  });

  el.btnExportPlan.addEventListener('click', () => {
    if (el.btnExportPlan.getAttribute('aria-disabled') === 'true') return;
    const activePart = getActiveBatteryPart();
    const targetRes = activePart ? activePart.result : state.lastResult;
    const suffix = activePart ? `-bat${activePart.index}` : '';
    const baseName = `${sanitizeFilename(el.inputMissionName.value)}${suffix}`;
    const split = state.battery.splitResult;
    if (!activePart && split?.ok && split.batteryCount > 1) {
      const bytes = P.buildZipStore(split.missions.map(part => ({
        name: 'battery-' + part.index + '.plan',
        data: P.exportToQGCPlan({
          surveyPolygon: state.surveyPolygon, obstacles: state.obstacles,
          options: { ...state.options, lang: state.lang, homePosition: part.homePosition, routeReturn: true },
          result: part.result,
        }),
      })));
      downloadBlob(bytes, baseName + '.zip', 'application/zip');
      announce(t().annDownloaded(baseName + '.zip'));
      return;
    }
    const planJson = P.exportToQGCPlan({
      surveyPolygon: state.surveyPolygon,
      obstacles: state.obstacles,
      options: { ...state.options, lang: state.lang, homePosition: activePart?.homePosition || state.homePosition,
        routeReturn: activePart ? true : state.options.routeReturn },
      result: targetRes,
    });
    downloadBlob(planJson, `${baseName}.plan`, 'application/json;charset=utf-8');
    announce(t().annDownloaded(`${baseName}.plan`));
    trackEvent('export-plan', 'Download QGC .plan');
  });

  if (el.btnExportKmz) {
    el.btnExportKmz.addEventListener('click', () => {
      if (el.btnExportKmz.getAttribute('aria-disabled') === 'true') return;
      const split = state.battery.enabled ? state.battery.splitResult : null;
      const activePart = getActiveBatteryPart();
      const suffix = activePart ? `-bat${activePart.index}` : '';
      const baseName = `${sanitizeFilename(el.inputMissionName.value)}${suffix}`;
      const batteryMissions = activePart
        ? [activePart]
        : split && split.ok && split.batteryCount > 1
          ? split.missions
          : null;
      const kmzBytes = P.exportToDJIKMZ({
        options: { ...state.options, lang: state.lang, homePosition: state.homePosition },
        result: activePart ? activePart.result : state.lastResult,
        batteryMissions,
        droneProfile: state.djiDrone,
      });
      downloadBlob(kmzBytes, `${baseName}.kmz`, 'application/vnd.google-earth.kmz');
      announce(t().annDownloaded(`${baseName}.kmz`));
      trackEvent('export-kmz', 'Download DJI Pilot 2 (.kmz)');
    });
  }

  el.btnExportGeojson.addEventListener('click', () => {
    if (el.btnExportGeojson.getAttribute('aria-disabled') === 'true') return;
    const activePart = getActiveBatteryPart();
    const targetRes = activePart ? activePart.result : state.lastResult;
    const suffix = activePart ? `-bat${activePart.index}` : '';
    const baseName = `${sanitizeFilename(el.inputMissionName.value)}${suffix}`;
    const geojson = P.exportToGeoJSON({
      surveyPolygon: state.surveyPolygon,
      obstacles: state.obstacles,
      options: { ...state.options, lang: state.lang, homePosition: state.homePosition },
      result: targetRes,
    });
    downloadBlob(geojson, `${baseName}.geojson`, 'application/geo+json;charset=utf-8');
    announce(t().annDownloaded(`${baseName}.geojson`));
    trackEvent('export-geojson', 'Download GeoJSON');
  });

  // =========================================================================
  // Place & Coordinate Search + Geolocation ("My Location")
  // =========================================================================

  function parseDmsToken(raw) {
    const m = raw.trim().match(/^(-?\d+(?:\.\d+)?)\s*°?\s*(\d+(?:\.\d+)?)?\s*['′]?\s*(\d+(?:\.\d+)?)?\s*["″]?\s*([NSEW])?$/i);
    if (!m) return null;
    const deg = parseFloat(m[1]);
    const min = m[2] ? parseFloat(m[2]) : 0;
    const sec = m[3] ? parseFloat(m[3]) : 0;
    const hemi = (m[4] || '').toUpperCase();
    let val = Math.abs(deg) + min / 60 + sec / 3600;
    if (deg < 0 || hemi === 'S' || hemi === 'W') val = -val;
    return Number.isFinite(val) ? { val, hemi } : null;
  }

  function parseDirectCoordinates(text) {
    const trimmed = String(text || '').trim();
    if (!trimmed) return null;
    // Simple decimal pair: "37.8715, 32.4846" or "37.8715 32.4846"
    const dec = trimmed.match(/^(-?\d+(?:\.\d+)?)\s*[,;\s]\s*(-?\d+(?:\.\d+)?)$/);
    if (dec) {
      const lat = parseFloat(dec[1]);
      const lon = parseFloat(dec[2]);
      if (lat >= -90 && lat <= 90 && lon >= -180 && lon <= 180) return { lat, lon };
    }
    // DMS or hemisphere-tagged pair separated by comma or whitespace
    const parts = trimmed.includes(',') ? trimmed.split(',') : trimmed.split(/\s+(?=\d|-)/);
    if (parts.length === 2) {
      const a = parseDmsToken(parts[0]);
      const b = parseDmsToken(parts[1]);
      if (a && b) {
        let lat = a.val;
        let lon = b.val;
        if ((a.hemi === 'E' || a.hemi === 'W') && (b.hemi === 'N' || b.hemi === 'S')) {
          lat = b.val;
          lon = a.val;
        }
        if (lat >= -90 && lat <= 90 && lon >= -180 && lon <= 180) return { lat, lon };
      }
    }
    return null;
  }

  function showSearchPin(lat, lon, label, zoom = 16) {
    layers.searchPin.clearLayers();
    const icon = L.divIcon({
      className: '',
      html: '<div class="user-loc-pin"></div>',
      iconSize: [16, 16],
      iconAnchor: [8, 8],
    });
    const marker = L.marker([lat, lon], { icon, interactive: true }).addTo(layers.searchPin);
    if (label) marker.bindTooltip(label).openTooltip();
    map.flyTo([lat, lon], Math.max(map.getZoom(), zoom), { duration: 0.7 });
  }

  function setSearchOpen(open) {
    if (!el.searchPopover || !el.btnSearchToggle) return;
    el.searchPopover.hidden = !open;
    el.btnSearchToggle.setAttribute('aria-expanded', open ? 'true' : 'false');
    if (open && el.searchInput) {
      el.searchInput.focus();
      el.searchInput.select();
    } else if (el.searchResults && el.searchStatus) {
      el.searchResults.hidden = true;
      el.searchStatus.hidden = true;
    }
  }

  if (el.btnSearchToggle) {
    el.btnSearchToggle.addEventListener('click', () => {
      setSearchOpen(el.searchPopover.hidden);
    });
  }
  if (el.btnSearchClose) {
    el.btnSearchClose.addEventListener('click', () => setSearchOpen(false));
  }

  if (el.searchForm) {
    el.searchForm.addEventListener('submit', async (ev) => {
      ev.preventDefault();
      const query = (el.searchInput.value || '').trim();
      if (!query) return;
      const dict = t();
      el.searchResults.innerHTML = '';
      el.searchResults.hidden = true;

      const coords = parseDirectCoordinates(query);
      if (coords) {
        const msg = dict.searchCoordsFound(coords.lat.toFixed(5), coords.lon.toFixed(5));
        showSearchPin(coords.lat, coords.lon, msg, 16);
        el.searchStatus.hidden = false;
        el.searchStatus.textContent = msg;
        announce(msg);
        return;
      }

      el.searchStatus.hidden = false;
      el.searchStatus.textContent = dict.searchLoading;
      try {
        const url = `https://nominatim.openstreetmap.org/search?format=json&limit=5&accept-language=${encodeURIComponent(state.lang)}&q=${encodeURIComponent(query)}`;
        const resp = await fetch(url, { headers: { Accept: 'application/json' } });
        if (!resp.ok) throw new Error('HTTP ' + resp.status);
        const items = await resp.json();
        if (!Array.isArray(items) || items.length === 0) {
          el.searchStatus.textContent = dict.searchNoResults;
          return;
        }
        el.searchStatus.textContent = dict.searchFoundCount(items.length);
        el.searchResults.hidden = false;
        for (const item of items) {
          const lat = parseFloat(item.lat);
          const lon = parseFloat(item.lon);
          if (!Number.isFinite(lat) || !Number.isFinite(lon)) continue;
          const li = document.createElement('li');
          const btn = document.createElement('button');
          btn.type = 'button';
          btn.className = 'search-result-btn';
          btn.textContent = item.display_name || `${lat.toFixed(5)}, ${lon.toFixed(5)}`;
          btn.addEventListener('click', () => {
            showSearchPin(lat, lon, item.display_name || '', 15);
            setSearchOpen(false);
            announce(item.display_name || dict.searchCoordsFound(lat.toFixed(5), lon.toFixed(5)));
          });
          li.append(btn);
          el.searchResults.append(li);
        }
      } catch {
        el.searchStatus.textContent = dict.searchError;
      }
    });
  }

  if (el.btnLocateMe) {
    el.btnLocateMe.addEventListener('click', () => {
      const dict = t();
      if (!navigator.geolocation) {
        announce(dict.locateUnsupported);
        return;
      }
      el.btnLocateMe.setAttribute('aria-busy', 'true');
      navigator.geolocation.getCurrentPosition(
        (pos) => {
          el.btnLocateMe.removeAttribute('aria-busy');
          const { latitude, longitude } = pos.coords;
          const msg = dict.locateSuccess(latitude.toFixed(5), longitude.toFixed(5));
          showSearchPin(latitude, longitude, msg, 16);
          announce(msg);
        },
        () => {
          el.btnLocateMe.removeAttribute('aria-busy');
          announce(dict.locateDenied);
        },
        { enableHighAccuracy: true, timeout: 10000 }
      );
    });
  }

  // =========================================================================
  // Camera Overlap / GSD Calculator & Multi-Battery Controls
  // =========================================================================

  if (el.selCameraPreset) {
    el.selCameraPreset.addEventListener('change', () => {
      state.camera.preset = el.selCameraPreset.value;
      const preset = P.CAMERA_PRESETS && P.CAMERA_PRESETS[state.camera.preset];
      if (preset) {
        state.camera.sensorWidthMm = preset.sensorWidthMm;
        state.camera.sensorHeightMm = preset.sensorHeightMm;
        state.camera.focalLengthMm = preset.focalLengthMm;
        state.camera.imageWidthPx = preset.imageWidthPx;
        if (el.numCamSw) el.numCamSw.value = String(preset.sensorWidthMm);
        if (el.numCamSh) el.numCamSh.value = String(preset.sensorHeightMm);
        if (el.numCamFl) el.numCamFl.value = String(preset.focalLengthMm);
        if (el.numCamIw) el.numCamIw.value = String(preset.imageWidthPx);
      }
      updateCameraReadout();
    });
  }

  [
    [el.numFrontOverlap, 'frontOverlap'],
    [el.numSideOverlap, 'sideOverlap'],
    [el.numCamSw, 'sensorWidthMm'],
    [el.numCamSh, 'sensorHeightMm'],
    [el.numCamFl, 'focalLengthMm'],
    [el.numCamIw, 'imageWidthPx'],
  ].forEach(([input, key]) => {
    if (!input) return;
    input.addEventListener('input', () => {
      const val = Number(input.value);
      if (input.value && Number.isFinite(val) && val >= Number(input.min) && val <= Number(input.max)) {
        state.camera[key] = val;
        updateCameraReadout();
      }
    });
    input.addEventListener('change', () => { input.value = state.camera[key]; });
  });

  if (el.btnApplyCamera) {
    el.btnApplyCamera.addEventListener('click', () => {
      const fp = updateCameraReadout();
      if (!fp) return;
      deactivateAutoOptimize();
      state.options.spacing = Math.max(2, Math.min(150, Math.round(fp.spacing * 10) / 10));
      state.options.triggerDistance = Math.max(1, Math.round(fp.triggerDistance * 10) / 10);
      el.inputSpacing.value = el.numSpacing.value = String(state.options.spacing);
      el.numTrigger.value = String(state.options.triggerDistance);
      const preset = P.CAMERA_PRESETS && P.CAMERA_PRESETS[state.camera.preset];
      if (preset && preset.djiProfile && el.selDjiDrone) {
        state.djiDrone = preset.djiProfile;
        el.selDjiDrone.value = preset.djiProfile;
      }
      recomputeAndRender();
      announce(t().annCameraApplied(state.options.spacing, state.options.triggerDistance));
    });
  }

  if (el.chkBatterySplit) {
    el.chkBatterySplit.addEventListener('change', () => {
      state.battery.enabled = el.chkBatterySplit.checked;
      state.battery.selectedIndex = 0;
      recomputeAndRender();
    });
  }
  if (el.numBatteryMin) {
    el.numBatteryMin.addEventListener('change', () => {
      state.battery.maxMinutes = Math.max(2, Math.min(120, Number(el.numBatteryMin.value) || 15));
      el.numBatteryMin.value = String(state.battery.maxMinutes);
      if (state.battery.enabled) recomputeAndRender();
    });
  }
  if (el.numBatteryReserve) {
    el.numBatteryReserve.addEventListener('change', () => {
      state.battery.reservePercent = Math.max(0, Math.min(50, Number(el.numBatteryReserve.value || 20)));
      el.numBatteryReserve.value = String(state.battery.reservePercent);
      if (state.battery.enabled) recomputeAndRender();
    });
  }
  if (el.selDjiDrone) {
    el.selDjiDrone.addEventListener('change', () => {
      state.djiDrone = el.selDjiDrone.value;
    });
  }

  function setSidebarCollapsed(collapsed, immediate = false) {
    el.controlPanel.classList.toggle('collapsed', collapsed);
    el.btnToggleSidebar.setAttribute('aria-expanded', collapsed ? 'false' : 'true');
    el.btnToggleSidebar.textContent = collapsed ? '▴' : '▾';
    if (immediate) {
      map.invalidateSize();
    } else {
      setTimeout(() => map.invalidateSize(), 60);
    }
  }

  el.btnToggleSidebar.addEventListener('click', (ev) => {
    ev.stopPropagation();
    setSidebarCollapsed(!el.controlPanel.classList.contains('collapsed'));
  });

  if (el.panelHeader) {
    el.panelHeader.addEventListener('click', (ev) => {
      if (!window.matchMedia('(max-width: 900px)').matches) return;
      if (ev.target && ev.target.closest('button, select, a, input')) return;
      setSidebarCollapsed(!el.controlPanel.classList.contains('collapsed'));
    });
  }

  if (el.btnOpenGuide && el.guideDialog) {
    el.btnOpenGuide.addEventListener('click', () => {
      if (typeof el.guideDialog.showModal === 'function') {
        el.guideDialog.showModal();
      } else {
        el.guideDialog.setAttribute('open', '');
      }
    });
    // Light-dismiss backdrop fallback for browsers without closedby="any"
    el.guideDialog.addEventListener('click', (ev) => {
      if (ev.target === el.guideDialog && typeof el.guideDialog.close === 'function') {
        el.guideDialog.close();
      }
    });
  }

  // Start with the bottom sheet collapsed on mobile so the map gets primary screen real estate
  if (window.matchMedia('(max-width: 900px)').matches) {
    setSidebarCollapsed(true, true);
  }

  // Boot with detected language + deep-link query params + default scenario
  function applyInitialUrlParams() {
    let params;
    try {
      params = new URLSearchParams(window.location.search);
    } catch {
      loadPreset('field');
      return { optimize: false };
    }

    const preset = params.get('preset');
    const validPreset = preset && ['field', 'barrier', 'corridor'].includes(preset) ? preset : 'field';

    loadPreset(validPreset);
    const altitude = Number(params.get('altitude'));
    if (Number.isFinite(altitude) && altitude >= 2 && altitude <= 400) {
      state.options.altitude = altitude;
      if (el.inputAltitude) el.inputAltitude.value = String(Math.min(150, Math.max(5, altitude)));
      if (el.numAltitude) el.numAltitude.value = String(altitude);
    }

    const camera = params.get('camera');
    if (camera && el.selCameraPreset && P.CAMERA_PRESETS && P.CAMERA_PRESETS[camera]) {
      el.selCameraPreset.value = camera;
      el.selCameraPreset.dispatchEvent(new Event('change'));
    }

    const frontOverlap = Number(params.get('frontOverlap'));
    if (params.has('frontOverlap') && Number.isFinite(frontOverlap) && frontOverlap >= 0 && frontOverlap <= 95 && el.numFrontOverlap) {
      state.camera.frontOverlap = frontOverlap;
      el.numFrontOverlap.value = String(frontOverlap);
    }

    const sideOverlap = Number(params.get('sideOverlap'));
    if (params.has('sideOverlap') && Number.isFinite(sideOverlap) && sideOverlap >= 0 && sideOverlap <= 95 && el.numSideOverlap) {
      state.camera.sideOverlap = sideOverlap;
      el.numSideOverlap.value = String(sideOverlap);
    }

    const drone = params.get('drone');
    if (drone && el.selDjiDrone && Array.from(el.selDjiDrone.options).some((o) => o.value === drone)) {
      state.djiDrone = drone;
      el.selDjiDrone.value = drone;
    }

    const panel = params.get('panel');
    if (panel === 'camera' && el.selCameraPreset) {
      const details = el.selCameraPreset.closest('details');
      if (details) details.open = true;
    } else if (panel === 'battery' && el.chkBatterySplit) {
      const details = el.chkBatterySplit.closest('details');
      if (details) details.open = true;
      el.chkBatterySplit.checked = true;
      state.battery.enabled = true;
    } else if (panel === 'advanced' && el.chk2Opt) {
      const details = el.chk2Opt.closest('details');
      if (details) details.open = true;
    }

    if (params.get('applyCamera') === '1' && el.btnApplyCamera) {
      const fp = updateCameraReadout();
      if (fp) {
        state.options.spacing = Math.max(2, Math.min(150, Math.round(fp.spacing * 10) / 10));
        state.options.triggerDistance = Math.max(1, Math.round(fp.triggerDistance * 10) / 10);
        if (el.inputSpacing) el.inputSpacing.value = String(state.options.spacing);
        if (el.numSpacing) el.numSpacing.value = String(state.options.spacing);
        if (el.numTrigger) el.numTrigger.value = String(state.options.triggerDistance);
      }
    }

    return { preset: validPreset, optimize: params.get('optimize') === '1' };
  }

  function captureProject() {
    const { enabled, maxMinutes, reservePercent } = state.battery;
    return {
      schema: 'survey-planner/1', name: el.inputMissionName.value,
      surveyPolygon: state.surveyPolygon, vertexOffsets: state.vertexOffsets,
      obstacles: state.obstacles, homePosition: state.homePosition,
      options: state.options, camera: state.camera, djiDrone: state.djiDrone,
      battery: { enabled, maxMinutes, reservePercent },
    };
  }

  function restoreProject(data) {
    const check = ok => { if (!ok) throw new Error('Invalid project'); };
    const bounded = (v, min, max) => Number.isFinite(v) && v >= min && v <= max;
    const point = p => p && bounded(p.lat, -90, 90) && bounded(p.lon, -180, 180);
    const ring = pts => Array.isArray(pts) && pts.length >= 3 && pts.every(point);
    const { surveyPolygon, vertexOffsets, obstacles, options, battery, camera, homePosition } = data;
    check(data.schema === 'survey-planner/1' && typeof data.name === 'string');
    check(Array.isArray(surveyPolygon) && (!surveyPolygon.length || ring(surveyPolygon)));
    check(Array.isArray(vertexOffsets) && vertexOffsets.length === surveyPolygon.length &&
      vertexOffsets.every(n => bounded(n, -50, 80)));
    check(homePosition === null || point(homePosition));
    check(Array.isArray(obstacles) && obstacles.every(o => typeof o.name === 'string' &&
      !/[<>]/.test(o.name) && Number.isSafeInteger(o.id) && o.id > 0 && o.id < 1e9 && !o.inclusion &&
      (o.type === 'polygon' ? ring(o.vertices) :
        o.type === 'circle' && point(o.center) && bounded(o.radius, 0.01, 1e6))));
    check(new Set(obstacles.map(o => o.id)).size === obstacles.length);
    const validShape = (source, model) => Object.keys(model).every(k =>
      Object.hasOwn(source, k) && (k === 'startVertexIndex' || (typeof source[k] === typeof model[k] &&
        (typeof model[k] !== 'number' || Number.isFinite(source[k])))));
    options.additionalPolygons ??= [];
    options.clipToBoundary ??= false;
    check(Array.isArray(options.additionalPolygons) && options.additionalPolygons.every(ring));
    check(validShape(options, state.options) && validShape(camera, state.camera));
    check(options.startVertexIndex === null || (Number.isInteger(options.startVertexIndex) &&
      bounded(options.startVertexIndex, 0, surveyPolygon.length - 1)));
    check(bounded(options.spacing, 2, 150) && bounded(options.clearance, 0, 30) &&
      bounded(options.speed, 0.5, 30) && bounded(options.altitude, 2, 400) &&
      bounded(options.triggerDistance, 1, 200) && bounded(options.turnaroundDistance, 0, 50) &&
      bounded(options.boundaryInset, 0, 100) && bounded(options.gridAngle, -180, 180) &&
      Number.isInteger(options.entryPoint) && bounded(options.entryPoint, 0, 3));
    check(typeof battery.enabled === 'boolean' && bounded(battery.maxMinutes, 2, 120) &&
      bounded(battery.reservePercent, 0, 50));
    check([...el.selCameraPreset.options].some(o => o.value === camera.preset) &&
      [...el.selDjiDrone.options].some(o => o.value === data.djiDrone));
    check(bounded(camera.frontOverlap, 0, 95) && bounded(camera.sideOverlap, 0, 95) &&
      camera.sensorWidthMm > 0 && camera.sensorHeightMm > 0 && camera.focalLengthMm > 0 && camera.imageWidthPx > 0);
    stopSim();
    deactivateAutoOptimize();
    setMode('select');
    state.selectedVertexIndex = state.selectedObstacleId = null;
    const pick = (model, source) => Object.fromEntries(Object.keys(model).map(k => [k, source[k]]));
    Object.assign(state, { surveyPolygon, vertexOffsets, obstacles, homePosition,
      options: pick(state.options, options), camera: pick(state.camera, camera), djiDrone: data.djiDrone });
    nextObsId = obstacles.reduce((n, o) => Math.max(n, o.id + 1), 1);
    state.battery = { ...battery, selectedIndex: 0, splitResult: null };
    el.inputMissionName.value = data.name;
    syncControlsFromOptions();
    for (const [input, value] of [
      [el.numSpeed, options.speed], [el.numTrigger, options.triggerDistance],
      [el.numBatteryMin, battery.maxMinutes], [el.numBatteryReserve, battery.reservePercent],
      [el.selCameraPreset, camera.preset], [el.selDjiDrone, data.djiDrone],
      [el.numFrontOverlap, camera.frontOverlap], [el.numSideOverlap, camera.sideOverlap],
      [el.numCamSw, camera.sensorWidthMm], [el.numCamSh, camera.sensorHeightMm],
      [el.numCamFl, camera.focalLengthMm], [el.numCamIw, camera.imageWidthPx],
    ]) input.value = value;
    for (const [input, value] of [
      [el.chkBatterySplit, battery.enabled], [el.chkAlternate, options.flyAlternateTransects],
      [el.chkApproach, options.routeApproach], [el.chkReturn, options.routeReturn],
      [el.chkHover, options.hoverAndCapture], [el.chkShowWp, options.showWaypoints],
      [el.chkShowClearance, options.showClearance],
    ]) input.checked = value;
    recomputeAndRender();
    fitToMission();
  }

  // Let the header resize the mobile sheet without taking over map gestures.
  let dragSheet = null;
  el.panelHeader.addEventListener('pointerdown', e => {
    if (!matchMedia('(max-width: 900px)').matches || e.target.closest('button, select, a, input')) return;
    dragSheet = { start: e.clientY, moved: false };
    el.panelHeader.setPointerCapture(e.pointerId);
  });
  el.panelHeader.addEventListener('pointermove', e => {
    if (!dragSheet || Math.abs(dragSheet.start - e.clientY) < 8) return;
    dragSheet.moved = true;
    const height = innerHeight - e.clientY;
    el.controlPanel.style.setProperty('--sheet-height', Math.min(innerHeight * .86, Math.max(200, height)) + 'px');
    setSidebarCollapsed(height < 150, true);
  });
  el.panelHeader.addEventListener('pointerup', () => {
    if (dragSheet?.moved) {
      el.panelHeader.addEventListener('click', e => e.stopImmediatePropagation(), { once: true, capture: true });
    }
    dragSheet = null;
  });
  el.panelHeader.addEventListener('pointercancel', () => { dragSheet = null; });
  map.on('zoomend', () => { if (state.lastResult) renderMap(state.lastResult); });

  applyLanguage(state.lang, false);
  const bootOpts = applyInitialUrlParams();
  recomputeAndRender();
  if (bootOpts.optimize) {
    runAutoOptimize();
  }
  recordProject = window.setupProjects({
    capture: captureProject, restore: restoreProject, translate: t,
    download: data => downloadBlob(data, sanitizeFilename(el.inputMissionName.value) + '.survey.json', 'application/json'),
    hasDraft: () => state.draftPoints.length > 0,
  });
  el.controlPanel.addEventListener('change', () => recordProject());
  el.inputMissionName.addEventListener('input', () => recordProject('name'));
})();
