/* Interactive Map UI & Controller for Survey Obstacle Planner */
(function () {
  'use strict';

  const P = window.SurveyObstaclePlanner;
  const L = window.L;

  // =========================================================================
  // Application State
  // =========================================================================

  let nextObsId = 1;
  const state = {
    mode: 'select', // 'select' | 'survey' | 'obstacle-poly' | 'obstacle-circle' | 'home'
    surveyPolygon: [],
    obstacles: [], // { id, type:'polygon'|'circle', name, vertices?, center?, radius?, inclusion:false }
    homePosition: null,
    draftPoints: [],
    draftCircleCenter: null,
    draftCirclePreviewRadius: 0,
    lastResult: null,
    options: {
      gridAngle: 0,
      spacing: 15,
      clearance: 2.0,
      turnaroundDistance: 0,
      altitude: 30,
      entryPoint: 0,
      optimizeOrder: true,
      refly90Degrees: false,
      flyAlternateTransects: false,
      routeApproach: true,
      routeReturn: true,
      hoverAndCapture: false,
      triggerDistance: 15,
      speed: 6,
      showClearance: true,
      showWaypoints: true,
    },
  };

  // =========================================================================
  // Built-in Demo Presets
  // =========================================================================

  function buildPreset(name) {
    if (name === 'barrier') {
      // Exact QGC SurveyComplexItemObstacleTest long-barrier 2-opt benchmark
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
        obstacles: [{ id: nextObsId++, type: 'polygon', name: 'Uzun Bariyer', vertices: barrier, inclusion: false }],
        homePosition: proj.toGeo({ x: -35, y: -50 }),
        options: { gridAngle: 0, spacing: 10, turnaroundDistance: 0, clearance: 2.0, entryPoint: 0, refly90Degrees: false },
      };
    }

    if (name === 'corridor') {
      // Concave U-obstacle + circular obstacle stress test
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
          { id: nextObsId++, type: 'polygon', name: 'U-Şekilli Yapı', vertices: uObstacle, inclusion: false },
          { id: nextObsId++, type: 'circle', name: 'Yüksek Direk', center: proj.toGeo({ x: 165, y: -78 }), radius: 18, inclusion: false },
        ],
        homePosition: proj.toGeo({ x: -38, y: -70 }),
        options: { gridAngle: 15, spacing: 16, turnaroundDistance: 6, clearance: 2.0, entryPoint: 0, refly90Degrees: false },
      };
    }

    // Default: realistic agricultural field near Konya plain with polygon building + circular trees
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
        { id: nextObsId++, type: 'polygon', name: 'Depo / Yapı', vertices: barn, inclusion: false },
        { id: nextObsId++, type: 'circle', name: 'Ağaç Kümesi', center: proj.toGeo({ x: 178, y: -96 }), radius: 22, inclusion: false },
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
    grid: L.layerGroup(), // Empty layer shows clean dark coordinate grid backdrop
  };
  let activeBasemap = 'satellite';
  baseLayers.satellite.addTo(map);

  const layers = {
    survey: L.layerGroup().addTo(map),
    clearance: L.layerGroup().addTo(map),
    obstacles: L.layerGroup().addTo(map),
    route: L.layerGroup().addTo(map),
    waypoints: L.layerGroup().addTo(map),
    handles: L.layerGroup().addTo(map),
    draft: L.layerGroup().addTo(map),
  };

  // =========================================================================
  // DOM References
  // =========================================================================

  const el = {
    mapContainer: document.getElementById('map'),
    toolbar: document.getElementById('draw-toolbar'),
    toolButtons: Array.from(document.querySelectorAll('#draw-toolbar [data-mode]')),
    drawBanner: document.getElementById('draw-banner'),
    drawBannerText: document.getElementById('draw-banner-text'),
    btnDrawUndo: document.getElementById('btn-draw-undo'),
    btnDrawFinish: document.getElementById('btn-draw-finish'),
    btnDrawCancel: document.getElementById('btn-draw-cancel'),
    btnFit: document.getElementById('btn-fit'),
    btnClearAll: document.getElementById('btn-clear-all'),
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
    inputTurnaround: document.getElementById('input-turnaround'),
    numTurnaround: document.getElementById('num-turnaround'),
    inputAltitude: document.getElementById('input-altitude'),
    numAltitude: document.getElementById('num-altitude'),
    quickAngleBtns: Array.from(document.querySelectorAll('[data-angle]')),
    entryBtns: Array.from(document.querySelectorAll('[data-entry]')),
    btnRotateEntry: document.getElementById('btn-rotate-entry'),
    chk2Opt: document.getElementById('chk-2opt'),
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
    controlPanel: document.querySelector('.control-panel'),
  };

  function announce(msg) {
    el.statusRegion.textContent = '';
    requestAnimationFrame(() => {
      el.statusRegion.textContent = msg;
    });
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
    layers.draft.clearLayers();

    el.toolButtons.forEach((btn) => {
      btn.setAttribute('aria-pressed', btn.dataset.mode === newMode ? 'true' : 'false');
    });

    el.mapContainer.classList.toggle('mode-draw', newMode !== 'select');
    updateDrawBanner();
    renderHandles();
  }

  function updateDrawBanner() {
    if (state.mode === 'select') {
      el.drawBanner.hidden = true;
      return;
    }
    el.drawBanner.hidden = false;
    el.btnDrawUndo.hidden = state.mode === 'home' || state.mode === 'obstacle-circle';
    el.btnDrawFinish.hidden = state.mode === 'home' || state.mode === 'obstacle-circle';

    if (state.mode === 'survey') {
      el.drawBannerText.textContent =
        state.draftPoints.length === 0
          ? 'Tarama Alanı: Haritada köşe noktalarına tıklayın (en az 3 nokta).'
          : `Tarama Alanı: ${state.draftPoints.length} köşe — Çift tıkla, ilk noktaya tıkla veya Enter ile bitir.`;
      el.btnDrawFinish.setAttribute('aria-disabled', state.draftPoints.length < 3 ? 'true' : 'false');
    } else if (state.mode === 'obstacle-poly') {
      el.drawBannerText.textContent =
        state.draftPoints.length === 0
          ? 'Poligon Engel: Engel köşelerini işaretleyin (en az 3 nokta).'
          : `Poligon Engel: ${state.draftPoints.length} köşe — Bitirmek için çift tıkla veya Enter.`;
      el.btnDrawFinish.setAttribute('aria-disabled', state.draftPoints.length < 3 ? 'true' : 'false');
    } else if (state.mode === 'obstacle-circle') {
      el.drawBannerText.textContent = !state.draftCircleCenter
        ? 'Daire Engel: Önce merkez noktasına tıklayın.'
        : `Daire Engel: Yarıçapı belirlemek için ikinci kez tıklayın (~${Math.max(3, Math.round(state.draftCirclePreviewRadius))} m).`;
    } else if (state.mode === 'home') {
      el.drawBannerText.textContent = 'Home / RTL Noktası: Kalkış ve eve dönüş noktası için haritaya tıklayın.';
    }
  }

  function finishDraftPolygon() {
    if (state.draftPoints.length < 3) return;
    if (state.mode === 'survey') {
      state.surveyPolygon = state.draftPoints.map((p) => ({ lat: p.lat, lon: p.lon }));
      announce(`Tarama alanı ${state.surveyPolygon.length} köşe ile oluşturuldu.`);
    } else if (state.mode === 'obstacle-poly') {
      state.obstacles.push({
        id: nextObsId++,
        type: 'polygon',
        name: `Poligon Engel #${state.obstacles.length + 1}`,
        vertices: state.draftPoints.map((p) => ({ lat: p.lat, lon: p.lon })),
        inclusion: false,
      });
      announce('Poligon engel eklendi.');
    }
    setMode('select');
    recomputeAndRender();
  }

  function renderDraft(cursorLatLng) {
    layers.draft.clearLayers();
    if (state.mode === 'survey' || state.mode === 'obstacle-poly') {
      const color = state.mode === 'survey' ? '#3b82f6' : '#ef4444';
      const pts = state.draftPoints.map((p) => [p.lat, p.lon]);
      if (pts.length >= 2) {
        L.polygon(pts, { color, weight: 2, dashArray: '6 4', fillOpacity: 0.14 }).addTo(layers.draft);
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
        if (idx === 0 && state.draftPoints.length >= 3) {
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

  // Map interaction events
  map.on('click', (e) => {
    const coord = { lat: e.latlng.lat, lon: e.latlng.lng };
    if (state.mode === 'survey' || state.mode === 'obstacle-poly') {
      // If clicking near first point with >=3 vertices, close polygon
      if (state.draftPoints.length >= 3) {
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
        state.obstacles.push({
          id: nextObsId++,
          type: 'circle',
          name: `Daire Engel #${state.obstacles.length + 1}`,
          center: state.draftCircleCenter,
          radius,
          inclusion: false,
        });
        announce(`Daire engel (${radius} m) eklendi.`);
        setMode('select');
        recomputeAndRender();
      }
    } else if (state.mode === 'home') {
      state.homePosition = coord;
      announce('Home noktası güncellendi.');
      setMode('select');
      recomputeAndRender();
    }
  });

  map.on('mousemove', (e) => {
    if (state.mode === 'survey' || state.mode === 'obstacle-poly') {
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
    if (state.mode === 'survey' || state.mode === 'obstacle-poly') {
      L.DomEvent.stopPropagation(e);
      // Avoid double-adding the last click point if almost identical
      if (state.draftPoints.length > 3) {
        const a = state.draftPoints[state.draftPoints.length - 1];
        const b = state.draftPoints[state.draftPoints.length - 2];
        if (P.geoDistance(a, b) < 0.5) state.draftPoints.pop();
      }
      finishDraftPolygon();
    }
  });

  document.addEventListener('keydown', (e) => {
    if (e.target && ['INPUT', 'TEXTAREA'].includes(e.target.tagName)) return;
    if (e.key === 'Escape' && state.mode !== 'select') {
      setMode('select');
    } else if (e.key === 'Enter' && (state.mode === 'survey' || state.mode === 'obstacle-poly')) {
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

  function recomputeAndRender() {
    const planOptions = {
      ...state.options,
      homePosition: state.homePosition,
    };
    const result = P.planSurvey({
      surveyPolygon: state.surveyPolygon,
      obstacles: state.obstacles,
      options: planOptions,
    });
    state.lastResult = result;

    renderMap(result);
    renderStats(result);
    renderObstacleList();
    updateExportState(result);
  }

  function renderMap(result) {
    layers.survey.clearLayers();
    layers.clearance.clearLayers();
    layers.obstacles.clearLayers();
    layers.route.clearLayers();
    layers.waypoints.clearLayers();

    // 1. Survey Polygon
    if (state.surveyPolygon.length >= 3) {
      L.polygon(
        state.surveyPolygon.map((c) => [c.lat, c.lon]),
        {
          color: '#60a5fa',
          weight: 2.2,
          fillColor: '#3b82f6',
          fillOpacity: 0.14,
        }
      ).addTo(layers.survey);
    }

    // 2. Expanded Obstacle Clearance Halos (from exact Clipper union + circumscribed octagons)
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

    // 3. Obstacles
    for (const obs of state.obstacles) {
      if (obs.type === 'polygon' && obs.vertices.length >= 3) {
        L.polygon(
          obs.vertices.map((c) => [c.lat, c.lon]),
          {
            color: obs.inclusion ? '#22c55e' : '#ef4444',
            weight: 2.2,
            fillColor: obs.inclusion ? '#22c55e' : '#ef4444',
            fillOpacity: obs.inclusion ? 0.1 : 0.34,
          }
        )
          .bindTooltip(obs.name, { sticky: true })
          .addTo(layers.obstacles);
      } else if (obs.type === 'circle' && obs.center && obs.radius > 0) {
        L.circle([obs.center.lat, obs.center.lon], {
          radius: obs.radius,
          color: obs.inclusion ? '#22c55e' : '#ef4444',
          weight: 2.2,
          fillColor: obs.inclusion ? '#22c55e' : '#ef4444',
          fillOpacity: obs.inclusion ? 0.1 : 0.34,
        })
          .bindTooltip(`${obs.name} (r=${obs.radius} m)`, { sticky: true })
          .addTo(layers.obstacles);
      }
    }

    // 4. Route lines: approach, departure, transit/detour (cyan dashed), coverage transects (yellow solid)
    if (result.ok && result.waypoints.length >= 2) {
      // Approach leg from Home to first waypoint
      if (state.homePosition && state.options.routeApproach && result.approachPoints.length >= 2) {
        L.polyline(
          result.approachPoints.map((c) => [c.lat, c.lon]),
          { color: '#22c55e', weight: 2.8, dashArray: '7 5', opacity: 0.9 }
        ).addTo(layers.route);
      }

      // Transit / detour legs
      for (const seg of result.transitSegments) {
        L.polyline(
          [
            [seg[0].lat, seg[0].lon],
            [seg[1].lat, seg[1].lon],
          ],
          { color: '#38bdf8', weight: 2.8, dashArray: '6 5', opacity: 0.95 }
        ).addTo(layers.route);
      }

      // Active coverage transects (yellow like QGC 68ce0baf2!)
      for (const seg of result.coverageSegments) {
        L.polyline(
          [
            [seg[0].lat, seg[0].lon],
            [seg[1].lat, seg[1].lon],
          ],
          { color: '#facc15', weight: 3.6, opacity: 1 }
        ).addTo(layers.route);
      }

      // Departure leg back to Home (RTL)
      if (state.homePosition && state.options.routeReturn && result.departurePoints.length >= 2) {
        L.polyline(
          result.departurePoints.map((c) => [c.lat, c.lon]),
          { color: '#22c55e', weight: 2.4, dashArray: '4 6', opacity: 0.85 }
        ).addTo(layers.route);
      }

      // 5. Numbered Waypoint Markers (like QGC a45903c8b)
      if (state.options.showWaypoints) {
        // Avoid overwhelming DOM on extremely dense grids (> 250 waypoints)
        const step = result.waypoints.length > 260 ? Math.ceil(result.waypoints.length / 260) : 1;
        for (let i = 0; i < result.waypoints.length; i += step) {
          const wp = result.waypoints[i];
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
            .bindTooltip(`WP ${wp.seq} — ${P.coordTypeLabel(wp.coordType)}`)
            .addTo(layers.waypoints);
        }
      }
    }

    renderHandles();
  }

  // Interactive draggable vertices, midpoints, circle handles, and Home pin
  function renderHandles() {
    layers.handles.clearLayers();
    if (state.mode !== 'select') return;

    const makeIcon = (cls, size = 12) =>
      L.divIcon({ className: '', html: `<div class="${cls}"></div>`, iconSize: [size, size], iconAnchor: [size / 2, size / 2] });

    // Survey polygon editable vertices + midpoints
    if (state.surveyPolygon.length >= 3) {
      const poly = state.surveyPolygon;
      for (let i = 0; i < poly.length; ++i) {
        const marker = L.marker([poly[i].lat, poly[i].lon], {
          draggable: true,
          icon: makeIcon('vertex-handle', 12),
          zIndexOffset: 500,
        }).addTo(layers.handles);

        marker.on('drag', (e) => {
          const ll = e.target.getLatLng();
          poly[i] = { lat: ll.lat, lon: ll.lng };
          recomputeAndRenderLight();
        });
        marker.on('dragend', () => recomputeAndRender());
        marker.on('contextmenu', (e) => {
          L.DomEvent.stopPropagation(e);
          if (poly.length > 3) {
            poly.splice(i, 1);
            recomputeAndRender();
          }
        });

        // Midpoint handle to insert new vertex
        const next = poly[(i + 1) % poly.length];
        const mid = { lat: (poly[i].lat + next.lat) * 0.5, lon: (poly[i].lon + next.lon) * 0.5 };
        const midMarker = L.marker([mid.lat, mid.lon], {
          icon: makeIcon('vertex-handle vertex-midpoint', 9),
          zIndexOffset: 400,
        })
          .bindTooltip('Köşe eklemek için tıkla')
          .addTo(layers.handles);
        midMarker.on('click', (e) => {
          L.DomEvent.stopPropagation(e);
          poly.splice(i + 1, 0, mid);
          recomputeAndRender();
        });
      }
    }

    // Obstacle handles
    for (const obs of state.obstacles) {
      if (obs.type === 'polygon') {
        for (let i = 0; i < obs.vertices.length; ++i) {
          const m = L.marker([obs.vertices[i].lat, obs.vertices[i].lon], {
            draggable: true,
            icon: makeIcon('vertex-handle vertex-obstacle', 12),
            zIndexOffset: 600,
          }).addTo(layers.handles);
          m.on('drag', (e) => {
            const ll = e.target.getLatLng();
            obs.vertices[i] = { lat: ll.lat, lon: ll.lng };
            recomputeAndRenderLight();
          });
          m.on('dragend', () => recomputeAndRender());
          m.on('contextmenu', (e) => {
            L.DomEvent.stopPropagation(e);
            if (obs.vertices.length > 3) {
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
          .bindTooltip(`${obs.name} — Taşımak için sürükle`)
          .addTo(layers.handles);
        centerMarker.on('drag', (e) => {
          const ll = e.target.getLatLng();
          obs.center = { lat: ll.lat, lon: ll.lng };
          recomputeAndRenderLight();
        });
        centerMarker.on('dragend', () => recomputeAndRender());

        const edgeCoord = P.geoAtDistanceAndAzimuth(obs.center, obs.radius, 90);
        const radiusMarker = L.marker([edgeCoord.lat, edgeCoord.lon], {
          draggable: true,
          icon: makeIcon('circle-radius-handle', 12),
          zIndexOffset: 660,
        })
          .bindTooltip(`Yarıçap: ${obs.radius} m (sürükleyerek değiştir)`)
          .addTo(layers.handles);
        radiusMarker.on('drag', (e) => {
          const ll = e.target.getLatLng();
          obs.radius = Math.max(2, Math.round(P.geoDistance(obs.center, { lat: ll.lat, lon: ll.lng })));
          recomputeAndRenderLight();
        });
        radiusMarker.on('dragend', () => recomputeAndRender());
      }
    }

    // Draggable Home marker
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
        .bindTooltip('Home / RTL (taşımak için sürükle, kaldırmak için sağ tıkla)')
        .addTo(layers.handles);
      hm.on('drag', (e) => {
        const ll = e.target.getLatLng();
        state.homePosition = { lat: ll.lat, lon: ll.lng };
        recomputeAndRenderLight();
      });
      hm.on('dragend', () => recomputeAndRender());
      hm.on('contextmenu', (e) => {
        L.DomEvent.stopPropagation(e);
        state.homePosition = null;
        recomputeAndRender();
      });
    }
  }

  // Live feedback while dragging without destroying active drag handles
  let rafPending = false;
  function recomputeAndRenderLight() {
    if (rafPending) return;
    rafPending = true;
    requestAnimationFrame(() => {
      rafPending = false;
      const result = P.planSurvey({
        surveyPolygon: state.surveyPolygon,
        obstacles: state.obstacles,
        options: { ...state.options, homePosition: state.homePosition },
      });
      state.lastResult = result;

      // Redraw non-handle layers only
      layers.survey.clearLayers();
      layers.clearance.clearLayers();
      layers.obstacles.clearLayers();
      layers.route.clearLayers();
      layers.waypoints.clearLayers();

      if (state.surveyPolygon.length >= 3) {
        L.polygon(
          state.surveyPolygon.map((c) => [c.lat, c.lon]),
          { color: '#60a5fa', weight: 2.2, fillColor: '#3b82f6', fillOpacity: 0.14 }
        ).addTo(layers.survey);
      }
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
        if (obs.type === 'polygon' && obs.vertices.length >= 3) {
          L.polygon(obs.vertices.map((c) => [c.lat, c.lon]), {
            color: obs.inclusion ? '#22c55e' : '#ef4444',
            weight: 2.2,
            fillOpacity: obs.inclusion ? 0.1 : 0.34,
          }).addTo(layers.obstacles);
        } else if (obs.type === 'circle' && obs.center && obs.radius > 0) {
          L.circle([obs.center.lat, obs.center.lon], {
            radius: obs.radius,
            color: obs.inclusion ? '#22c55e' : '#ef4444',
            weight: 2.2,
            fillOpacity: obs.inclusion ? 0.1 : 0.34,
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
    return mins > 0 ? `${mins} dk ${rem} sn` : `${rem} sn`;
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

    el.errorBox.hidden = true;
    const s = result.stats;
    el.statTotalDist.textContent = formatDist(s.totalDistance);
    el.statSplitDist.textContent = `${formatDist(s.coverageDistance)} / ${formatDist(s.transitDistance)}`;
    el.statCounts.textContent = `${s.transectCount} hat · ${s.waypointCount} WP`;
    el.statAreaTime.textContent = `${formatArea(s.effectiveAreaSqM)} · ${formatDuration(s.estimatedTimeSeconds)}`;

    if (s.savedBy2Opt > 1) {
      el.statOptBadge.hidden = false;
      el.statOptBadge.textContent = `2-Opt Kazancı: -${formatDist(s.savedBy2Opt)} (%${s.savedBy2OptPercent.toFixed(1)} daha kısa rota)`;
    } else {
      el.statOptBadge.hidden = true;
    }
  }

  function renderObstacleList() {
    el.obstacleCount.textContent = String(state.obstacles.length);
    el.obstacleEmpty.hidden = state.obstacles.length > 0;
    el.obstacleList.innerHTML = '';

    state.obstacles.forEach((obs) => {
      const li = document.createElement('li');
      li.className = 'obstacle-item';

      const top = document.createElement('div');
      top.className = 'obstacle-item-top';

      const title = document.createElement('span');
      title.className = 'obstacle-title';
      const dot = document.createElement('i');
      dot.className = 'obs-dot';
      const nameText = document.createElement('span');
      nameText.textContent =
        obs.type === 'circle' ? `${obs.name} (${obs.radius} m)` : `${obs.name} (${obs.vertices.length} köşe)`;
      title.append(dot, nameText);

      const actions = document.createElement('div');
      actions.className = 'obstacle-actions';

      const delBtn = document.createElement('button');
      delBtn.type = 'button';
      delBtn.className = 'tiny-btn';
      delBtn.textContent = 'Sil';
      delBtn.setAttribute('aria-label', `${obs.name} engelini sil`);
      delBtn.addEventListener('click', () => {
        state.obstacles = state.obstacles.filter((o) => o.id !== obs.id);
        announce(`${obs.name} silindi.`);
        recomputeAndRender();
      });
      actions.append(delBtn);

      top.append(title, actions);
      li.append(top);

      if (obs.type === 'circle') {
        const radiusRow = document.createElement('div');
        radiusRow.className = 'obstacle-radius-row';
        const lbl = document.createElement('label');
        lbl.textContent = 'Yarıçap';
        const slider = document.createElement('input');
        slider.type = 'range';
        slider.min = '2';
        slider.max = '100';
        slider.step = '1';
        slider.value = String(obs.radius);
        slider.setAttribute('aria-label', `${obs.name} yarıçapı metre`);
        const valSpan = document.createElement('span');
        valSpan.textContent = `${obs.radius} m`;

        slider.addEventListener('input', () => {
          obs.radius = Number(slider.value);
          valSpan.textContent = `${obs.radius} m`;
          nameText.textContent = `${obs.name} (${obs.radius} m)`;
          recomputeAndRenderLight();
        });
        slider.addEventListener('change', () => recomputeAndRender());

        radiusRow.append(lbl, slider, valSpan);
        li.append(radiusRow);
      }

      el.obstacleList.append(li);
    });
  }

  function updateExportState(result) {
    const disabled = !result || !result.ok || result.waypoints.length < 2;
    [el.btnExportKml, el.btnExportPlan, el.btnExportGeojson].forEach((btn) => {
      btn.setAttribute('aria-disabled', disabled ? 'true' : 'false');
    });
  }

  function fitToMission() {
    const pts = [...state.surveyPolygon];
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

  function sanitizeFilename(raw, fallback = 'survey-rotasi') {
    const clean = String(raw || '')
      .trim()
      .replace(/[^a-zA-Z0-9_\-ğüşıöçĞÜŞİÖÇ ]+/g, '')
      .replace(/\s+/g, '-');
    return clean || fallback;
  }

  // =========================================================================
  // Control Event Wiring
  // =========================================================================

  function bindRangePair(rangeEl, numEl, optionKey) {
    const apply = (val) => {
      const n = Number(val);
      if (!Number.isFinite(n)) return;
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
  bindRangePair(el.inputTurnaround, el.numTurnaround, 'turnaroundDistance');
  bindRangePair(el.inputAltitude, el.numAltitude, 'altitude');

  el.quickAngleBtns.forEach((btn) => {
    btn.addEventListener('click', () => {
      const ang = Number(btn.dataset.angle);
      state.options.gridAngle = ang;
      el.inputAngle.value = String(ang);
      el.numAngle.value = String(ang);
      recomputeAndRender();
    });
  });

  function setEntryPoint(entry) {
    state.options.entryPoint = entry;
    el.entryBtns.forEach((b) => b.setAttribute('aria-pressed', Number(b.dataset.entry) === entry ? 'true' : 'false'));
    recomputeAndRender();
  }

  el.entryBtns.forEach((btn) => {
    btn.addEventListener('click', () => setEntryPoint(Number(btn.dataset.entry)));
  });
  el.btnRotateEntry.addEventListener('click', () => setEntryPoint((state.options.entryPoint + 1) % 4));

  function bindCheckbox(chk, key) {
    chk.addEventListener('change', () => {
      state.options[key] = chk.checked;
      recomputeAndRender();
    });
  }
  bindCheckbox(el.chk2Opt, 'optimizeOrder');
  bindCheckbox(el.chkRefly, 'refly90Degrees');
  bindCheckbox(el.chkAlternate, 'flyAlternateTransects');
  bindCheckbox(el.chkApproach, 'routeApproach');
  bindCheckbox(el.chkReturn, 'routeReturn');
  bindCheckbox(el.chkHover, 'hoverAndCapture');
  bindCheckbox(el.chkShowClearance, 'showClearance');
  bindCheckbox(el.chkShowWp, 'showWaypoints');

  el.numTrigger.addEventListener('change', () => {
    state.options.triggerDistance = Math.max(1, Number(el.numTrigger.value) || 15);
    recomputeAndRender();
  });
  el.numSpeed.addEventListener('change', () => {
    state.options.speed = Math.max(0.5, Number(el.numSpeed.value) || 6);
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
    state.surveyPolygon = [];
    state.obstacles = [];
    state.homePosition = null;
    setMode('survey');
    recomputeAndRender();
    announce('Harita temizlendi. Yeni tarama alanı çizebilirsiniz.');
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
    el.inputTurnaround.value = el.numTurnaround.value = String(state.options.turnaroundDistance);
    el.inputAltitude.value = el.numAltitude.value = String(state.options.altitude);
    el.entryBtns.forEach((b) =>
      b.setAttribute('aria-pressed', Number(b.dataset.entry) === state.options.entryPoint ? 'true' : 'false')
    );
    el.chkRefly.checked = state.options.refly90Degrees;
    el.chk2Opt.checked = state.options.optimizeOrder;
  }

  function loadPreset(name) {
    const preset = buildPreset(name);
    state.surveyPolygon = preset.surveyPolygon;
    state.obstacles = preset.obstacles;
    state.homePosition = preset.homePosition;
    Object.assign(state.options, preset.options);
    syncControlsFromOptions();
    setMode('select');
    recomputeAndRender();
    fitToMission();
    announce('Hazır senaryo yüklendi.');
  }

  el.presetBtns.forEach((btn) => {
    btn.addEventListener('click', () => loadPreset(btn.dataset.preset));
  });

  el.kmlImport.addEventListener('change', async () => {
    const file = el.kmlImport.files && el.kmlImport.files[0];
    if (!file) return;
    try {
      const text = await file.text();
      const polygons = P.parseKMLPolygons(text);
      if (polygons.length === 0) {
        announce('KML dosyasında geçerli bir poligon bulunamadı.');
        el.errorBox.hidden = false;
        el.errorBox.textContent = 'Seçilen KML dosyasında geçerli bir <Polygon> bulunamadı.';
        return;
      }
      state.surveyPolygon = polygons[0];
      state.obstacles = polygons.slice(1).map((verts, i) => ({
        id: nextObsId++,
        type: 'polygon',
        name: `KML Engel #${i + 1}`,
        vertices: verts,
        inclusion: false,
      }));
      el.inputMissionName.value = file.name.replace(/\.kml$/i, '');
      setMode('select');
      recomputeAndRender();
      fitToMission();
      announce(`KML yüklendi: 1 tarama alanı, ${state.obstacles.length} engel.`);
    } catch {
      el.errorBox.hidden = false;
      el.errorBox.textContent = 'KML dosyası okunurken bir hata oluştu.';
    } finally {
      el.kmlImport.value = '';
    }
  });

  el.btnExportKml.addEventListener('click', () => {
    if (el.btnExportKml.getAttribute('aria-disabled') === 'true') return;
    const baseName = sanitizeFilename(el.inputMissionName.value);
    const kml = P.exportToKML({
      name: el.inputMissionName.value || 'Survey Rotası',
      surveyPolygon: state.surveyPolygon,
      obstacles: state.obstacles,
      options: { ...state.options, homePosition: state.homePosition },
      result: state.lastResult,
    });
    downloadBlob(kml, `${baseName}.kml`, 'application/vnd.google-earth.kml+xml;charset=utf-8');
    announce(`${baseName}.kml indirildi.`);
  });

  el.btnExportPlan.addEventListener('click', () => {
    if (el.btnExportPlan.getAttribute('aria-disabled') === 'true') return;
    const baseName = sanitizeFilename(el.inputMissionName.value);
    const planJson = P.exportToQGCPlan({
      surveyPolygon: state.surveyPolygon,
      obstacles: state.obstacles,
      options: { ...state.options, homePosition: state.homePosition },
      result: state.lastResult,
    });
    downloadBlob(planJson, `${baseName}.plan`, 'application/json;charset=utf-8');
    announce(`${baseName}.plan indirildi.`);
  });

  el.btnExportGeojson.addEventListener('click', () => {
    if (el.btnExportGeojson.getAttribute('aria-disabled') === 'true') return;
    const baseName = sanitizeFilename(el.inputMissionName.value);
    const geojson = P.exportToGeoJSON({
      surveyPolygon: state.surveyPolygon,
      obstacles: state.obstacles,
      options: { ...state.options, homePosition: state.homePosition },
      result: state.lastResult,
    });
    downloadBlob(geojson, `${baseName}.geojson`, 'application/geo+json;charset=utf-8');
    announce(`${baseName}.geojson indirildi.`);
  });

  el.btnToggleSidebar.addEventListener('click', () => {
    const collapsed = el.controlPanel.classList.toggle('collapsed');
    el.btnToggleSidebar.setAttribute('aria-expanded', collapsed ? 'false' : 'true');
    el.btnToggleSidebar.textContent = collapsed ? '▴' : '▾';
    setTimeout(() => map.invalidateSize(), 60);
  });

  // Boot with realistic default scenario so user immediately sees the algorithm working
  loadPreset('field');
})();
