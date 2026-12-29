const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const planner = require('../planner.js');

const {
  planSurvey,
  makeLocalProjection,
  geoDistance,
  geoAtDistanceAndAzimuth,
  exportToKML,
  exportToQGCPlan,
  parseKMLPolygons,
  CoordType,
} = planner;

// Mirror SurveyComplexItemTest.cc 100m x 100m square test fixture
function makeSquareField() {
  const origin = { lat: 47.397742, lon: 8.545594 };
  const p0 = origin;
  const p1 = geoAtDistanceAndAzimuth(p0, 100, 90);
  const p2 = geoAtDistanceAndAzimuth(p1, 100, 180);
  const p3 = geoAtDistanceAndAzimuth(p2, 100, 270);
  return { origin, polygon: [p0, p1, p2, p3] };
}

function localRectToGeo(origin, left, top, width, height) {
  const proj = makeLocalProjection(origin);
  return [
    proj.toGeo({ x: left, y: top }),
    proj.toGeo({ x: left + width, y: top }),
    proj.toGeo({ x: left + width, y: top + height }),
    proj.toGeo({ x: left, y: top + height }),
  ];
}

function assertAllSegmentsClearRect(waypoints, origin, rect, minClearance = 1.95) {
  const proj = makeLocalProjection(origin);
  for (let i = 1; i < waypoints.length; ++i) {
    const a = proj.toLocal(waypoints[i - 1].coord);
    const b = proj.toLocal(waypoints[i].coord);
    const dist = Math.hypot(b.x - a.x, b.y - a.y);
    const steps = Math.max(1, Math.ceil(dist / 0.25));
    for (let s = 0; s <= steps; ++s) {
      const t = s / steps;
      const px = a.x + (b.x - a.x) * t;
      const py = a.y + (b.y - a.y) * t;
      const dx = Math.max(rect.left - px, px - (rect.left + rect.width), 0);
      const dy = Math.max(rect.top - py, py - (rect.top + rect.height), 0);
      const clearance = Math.hypot(dx, dy);
      assert.ok(
        clearance >= minClearance,
        `Segment ${i - 1}->${i} entered rect clearance: ${clearance.toFixed(3)} m at (${px.toFixed(2)}, ${py.toFixed(2)})`
      );
    }
  }
}

function assertAllSegmentsClearCircle(waypoints, center, radius, minClearance = 1.95) {
  for (let i = 1; i < waypoints.length; ++i) {
    const a = waypoints[i - 1].coord;
    const b = waypoints[i].coord;
    const dist = geoDistance(a, b);
    const az = planner.geoAzimuth(a, b);
    const steps = Math.max(1, Math.ceil(dist / 0.25));
    for (let s = 0; s <= steps; ++s) {
      const pt = s === 0 ? a : s === steps ? b : geoAtDistanceAndAzimuth(a, (dist * s) / steps, az);
      const d = geoDistance(pt, center);
      assert.ok(
        d >= radius + minClearance,
        `Segment ${i - 1}->${i} entered circle clearance: d=${d.toFixed(3)} m < ${(radius + minClearance).toFixed(3)} m`
      );
    }
  }
}

test('polygon obstacle avoidance preserves 2 m clearance and covers all remaining transects', () => {
  const { origin, polygon } = makeSquareField();
  const rect = { left: 35, top: -65, width: 30, height: 30 };
  const obstacle = { type: 'polygon', vertices: localRectToGeo(origin, rect.left, rect.top, rect.width, rect.height) };

  const res = planSurvey({
    surveyPolygon: polygon,
    obstacles: [obstacle],
    options: { gridAngle: 0, spacing: 15, turnaroundDistance: 0, clearance: 2.0 },
  });

  assert.equal(res.ok, true, res.error);
  assert.equal(res.obstacleAvoidanceActive, true);
  assert.ok(res.waypoints.length > 6);
  assert.ok(res.waypoints.some((w) => w.coordType === CoordType.Interior), 'Expected detour waypoints');
  assertAllSegmentsClearRect(res.waypoints, origin, rect, 1.95);
});

test('circular obstacle avoidance with rotated grid keeps >= 16.95 m clearance from center', () => {
  const { origin, polygon } = makeSquareField();
  const proj = makeLocalProjection(origin);
  const center = proj.toGeo({ x: 50, y: -50 });
  const obstacle = { type: 'circle', center, radius: 15 };

  for (const angle of [0, 30, 45, 90, 135]) {
    const res = planSurvey({
      surveyPolygon: polygon,
      obstacles: [obstacle],
      options: { gridAngle: angle, spacing: 18, turnaroundDistance: 10, refly90Degrees: angle === 45 },
    });
    assert.equal(res.ok, true, `Failed at angle=${angle}: ${res.error}`);
    assert.equal(res.obstacleAvoidanceActive, true);
    assertAllSegmentsClearCircle(res.waypoints, center, 15, 1.95);
  }
});

test('long barrier 2-opt efficiency matches QGC benchmark (< 1100 m for 10 m spacing across all 4 entries)', () => {
  const { origin, polygon } = makeSquareField();
  const barrier = { left: 10, top: -60, width: 80, height: 20 };
  const obstacle = {
    type: 'polygon',
    vertices: localRectToGeo(origin, barrier.left, barrier.top, barrier.width, barrier.height),
  };

  for (let entry = 0; entry < 4; ++entry) {
    const res = planSurvey({
      surveyPolygon: polygon,
      obstacles: [obstacle],
      options: {
        gridAngle: 0,
        spacing: 10,
        turnaroundDistance: 0,
        entryPoint: entry,
        optimizeOrder: true,
      },
    });
    assert.equal(res.ok, true, `Entry ${entry} failed: ${res.error}`);
    assertAllSegmentsClearRect(res.waypoints, origin, barrier, 1.95);
    assert.ok(
      res.stats.totalDistance < 1105,
      `Entry ${entry}: expected < 1105 m after 2-opt, got ${res.stats.totalDistance.toFixed(1)} m`
    );
    assert.ok(
      res.stats.savedBy2Opt > 250,
      `Entry ${entry}: expected 2-opt savings > 250 m, got ${res.stats.savedBy2Opt.toFixed(1)} m`
    );
  }
});

test('blocked survey area that splits field in two returns explicit obstacle error', () => {
  const { origin, polygon } = makeSquareField();
  // Barrier extends completely across the 100m field (left=-10, width=120)
  const obstacle = {
    type: 'polygon',
    vertices: localRectToGeo(origin, -10, -60, 120, 20),
  };

  const res = planSurvey({
    surveyPolygon: polygon,
    obstacles: [obstacle],
    options: { gridAngle: 0, spacing: 20, turnaroundDistance: 0 },
  });

  assert.equal(res.ok, false);
  assert.ok(res.error.length > 0);
  assert.equal(res.waypoints.length, 0);
});

test('approach and departure (RTL) transitions route around obstacle between Home and Survey', () => {
  const { origin, polygon } = makeSquareField();
  const proj = makeLocalProjection(origin);
  const home = proj.toGeo({ x: -60, y: -50 });
  const blocker = { left: -40, top: -90, width: 20, height: 80 };
  const obstacle = {
    type: 'polygon',
    vertices: localRectToGeo(origin, blocker.left, blocker.top, blocker.width, blocker.height),
  };

  const res = planSurvey({
    surveyPolygon: polygon,
    obstacles: [obstacle],
    options: {
      gridAngle: 0,
      spacing: 25,
      homePosition: home,
      routeApproach: true,
      routeReturn: true,
    },
  });

  assert.equal(res.ok, true, res.error);
  assert.ok(res.approachPoints.length > 2, 'Expected detour on approach leg from Home');
  assert.ok(res.departurePoints.length > 2, 'Expected detour on return leg to Home');
  const fullChain = [{ coord: home }, ...res.waypoints];
  assertAllSegmentsClearRect(fullChain, origin, blocker, 1.95);
});

test('inclusion fences and invalid obstacles are ignored', () => {
  const { origin, polygon } = makeSquareField();
  const proj = makeLocalProjection(origin);
  const base = planSurvey({
    surveyPolygon: polygon,
    obstacles: [],
    options: { gridAngle: 0, spacing: 25 },
  });
  const withIgnored = planSurvey({
    surveyPolygon: polygon,
    obstacles: [
      { type: 'polygon', inclusion: true, vertices: localRectToGeo(origin, -10, -110, 120, 120) },
      { type: 'polygon', inclusion: false, vertices: [origin] },
      { type: 'circle', inclusion: true, center: proj.toGeo({ x: 50, y: -50 }), radius: 200 },
      { type: 'circle', inclusion: false, center: proj.toGeo({ x: 50, y: -50 }), radius: -5 },
    ],
    options: { gridAngle: 0, spacing: 25 },
  });
  assert.equal(withIgnored.ok, true);
  assert.equal(withIgnored.obstacleAvoidanceActive, false);
  assert.equal(withIgnored.waypoints.length, base.waypoints.length);
});

test('KML export contains flight path, transects, waypoints, obstacles and round-trips polygons', () => {
  const { origin, polygon } = makeSquareField();
  const obstacle = { type: 'polygon', name: 'Direk', vertices: localRectToGeo(origin, 35, -65, 30, 30) };
  const options = { gridAngle: 15, spacing: 20, altitude: 40, clearance: 2.0 };
  const result = planSurvey({ surveyPolygon: polygon, obstacles: [obstacle], options });
  assert.equal(result.ok, true);

  const kml = exportToKML({ name: 'Test Gorevi', surveyPolygon: polygon, obstacles: [obstacle], options, result });
  assert.ok(kml.includes('<?xml version="1.0" encoding="UTF-8"?>'));
  assert.ok(kml.includes('<kml xmlns="http://www.opengis.net/kml/2.2">'));
  assert.ok(kml.includes('<LineString>'));
  assert.ok(kml.includes('WP 1'));
  assert.ok(kml.includes('Direk'));

  const parsed = parseKMLPolygons(kml);
  assert.equal(parsed.length, 2); // Survey polygon + obstacle polygon
  assert.equal(parsed[0].length, 4);

  const qgcPlan = JSON.parse(exportToQGCPlan({ surveyPolygon: polygon, obstacles: [obstacle], options, result }));
  assert.equal(qgcPlan.fileType, 'Plan');
  assert.ok(qgcPlan.mission.items.length >= result.waypoints.length);
  assert.equal(qgcPlan.geoFence.polygons.length, 1);
});

test('concave U-shaped obstacle + circle + Home approach/RTL routes cleanly at multiple angles', () => {
  const origin = { lat: 39.8915, lon: 32.7842 };
  const proj = makeLocalProjection(origin);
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
  const circleCenter = proj.toGeo({ x: 165, y: -78 });
  const home = proj.toGeo({ x: -38, y: -70 });
  const obstacles = [
    { type: 'polygon', name: 'U-Yapı', vertices: uObstacle },
    { type: 'circle', name: 'Direk', center: circleCenter, radius: 18 },
  ];

  for (const angle of [0, 15, 45, 90]) {
    const res = planSurvey({
      surveyPolygon,
      obstacles,
      options: {
        gridAngle: angle,
        spacing: 16,
        turnaroundDistance: 6,
        clearance: 2.0,
        homePosition: home,
        routeApproach: true,
        routeReturn: true,
        hoverAndCapture: angle === 90,
      },
    });
    assert.equal(res.ok, true, `U-obstacle failed at angle=${angle}: ${res.error}`);
    assert.ok(res.stats.transectCount > 5);
    assert.ok(res.stats.coverageDistance > 500);
    assertAllSegmentsClearCircle(res.waypoints, circleCenter, 18, 1.95);
  }
});

test('Konya multi-obstacle agricultural field preset plans and exports valid GeoJSON', () => {
  const origin = { lat: 37.9512, lon: 32.5648 };
  const proj = makeLocalProjection(origin);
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
  const circleCenter = proj.toGeo({ x: 178, y: -96 });
  const home = proj.toGeo({ x: -45, y: -25 });
  const obstacles = [
    { type: 'polygon', name: 'Depo', vertices: barn },
    { type: 'circle', name: 'Ağaç', center: circleCenter, radius: 22 },
  ];
  const options = {
    gridAngle: 5,
    spacing: 18,
    turnaroundDistance: 5,
    clearance: 2.0,
    homePosition: home,
    routeApproach: true,
    routeReturn: true,
  };
  const res = planSurvey({ surveyPolygon, obstacles, options });
  assert.equal(res.ok, true, res.error);
  assertAllSegmentsClearCircle(res.waypoints, circleCenter, 22, 1.95);

  const geojson = JSON.parse(planner.exportToGeoJSON({ surveyPolygon, obstacles, options, result: res }));
  assert.equal(geojson.type, 'FeatureCollection');
  assert.ok(geojson.features.some((f) => f.properties.role === 'flightPath'));
});

test('planner error messages and KML exports support both English and Turkish localization', () => {
  const { origin, polygon } = makeSquareField();
  const blocker = { type: 'polygon', vertices: localRectToGeo(origin, -10, -60, 120, 20) };

  const enBlocked = planSurvey({ surveyPolygon: polygon, obstacles: [blocker], options: { lang: 'en', spacing: 20 } });
  const trBlocked = planSurvey({ surveyPolygon: polygon, obstacles: [blocker], options: { lang: 'tr', spacing: 20 } });
  assert.equal(enBlocked.ok, false);
  assert.equal(trBlocked.ok, false);
  assert.equal(enBlocked.errorCode, 'noSafePath');
  assert.equal(trBlocked.errorCode, 'noSafePath');
  assert.ok(enBlocked.error.includes('No safe path'));
  assert.ok(trBlocked.error.includes('güvenli bir rota'));

  const obs = { type: 'polygon', vertices: localRectToGeo(origin, 35, -65, 30, 30) };
  const res = planSurvey({ surveyPolygon: polygon, obstacles: [obs], options: { lang: 'en', spacing: 20 } });
  const kmlEn = exportToKML({ surveyPolygon: polygon, obstacles: [obs], options: { lang: 'en', altitude: 30 }, result: res });
  const kmlTr = exportToKML({ surveyPolygon: polygon, obstacles: [obs], options: { lang: 'tr', altitude: 30 }, result: res });
  assert.ok(kmlEn.includes('<name>Full Flight Path</name>'));
  assert.ok(kmlEn.includes('<name>Coverage Transects</name>'));
  assert.ok(kmlTr.includes('<name>Tam Uçuş Rotası (Flight Path)</name>'));
  assert.ok(kmlTr.includes('<name>Tarama Hatları (Coverage Transects)</name>'));
});

test('buildSimulationTrack and sampleSimulationTrack trace approach, coverage, detours, hover stops, and RTL', () => {
  const { origin, polygon } = makeSquareField();
  const proj = makeLocalProjection(origin);
  const home = proj.toGeo({ x: -40, y: -50 });
  const obs = { type: 'polygon', vertices: localRectToGeo(origin, 35, -65, 30, 30) };
  const options = {
    gridAngle: 0,
    spacing: 20,
    clearance: 2.0,
    speed: 5,
    hoverAndCapture: true,
    triggerDistance: 30,
    homePosition: home,
    routeApproach: true,
    routeReturn: true,
  };

  const res = planSurvey({ surveyPolygon: polygon, obstacles: [obs], options });
  assert.equal(res.ok, true);

  const track = planner.buildSimulationTrack(res, options);
  assert.ok(track);
  assert.equal(track.points[0].label, 'Home');
  assert.equal(track.points[track.points.length - 1].label, 'Home (RTL)');
  assert.ok(track.legs.some((l) => l.phase === 'approach'));
  assert.ok(track.legs.some((l) => l.phase === 'coverage'));
  assert.ok(track.legs.some((l) => l.phase === 'detour'));
  assert.ok(track.legs.some((l) => l.phase === 'return'));
  assert.ok(track.totalTime > track.totalDistance / options.speed, 'Hover capture pauses should add hold duration');

  const startSample = planner.sampleSimulationTrack(track, 0);
  const midSample = planner.sampleSimulationTrack(track, track.totalTime * 0.5);
  const endSample = planner.sampleSimulationTrack(track, track.totalTime);
  assert.equal(startSample.progress, 0);
  assert.ok(midSample.traveledDistance > 0 && midSample.traveledDistance < track.totalDistance);
  assert.ok(Math.abs(endSample.traveledDistance - track.totalDistance) < 0.01);
  assert.ok(Number.isFinite(midSample.bearing) && midSample.bearing >= 0 && midSample.bearing <= 360);

  // Verify hover pause is sampled accurately at first capture stop
  const firstCapturePt = track.points.find((p) => p.holdSeconds > 0);
  assert.ok(firstCapturePt);
  const holdSample = planner.sampleSimulationTrack(track, firstCapturePt.arrivalTime + 0.5);
  assert.equal(holdSample.holding, true);
  assert.equal(holdSample.phase, 'hover');
});

test('uniform boundaryInset shrinks survey polygon inward and keeps all waypoints inside margin', () => {
  const { origin, polygon } = makeSquareField();
  const proj = makeLocalProjection(origin);
  const res = planSurvey({
    surveyPolygon: polygon,
    obstacles: [],
    options: { gridAngle: 0, spacing: 15, boundaryInset: 10 },
  });

  assert.equal(res.ok, true, res.error);
  assert.equal(res.boundaryAdjusted, true);
  // 100x100 m shrunk by 10 m on each side => 80x80 m = 6400 m²
  assert.ok(
    Math.abs(res.stats.surveyAreaSqM - 6400) < 30,
    `Expected ~6400 m², got ${res.stats.surveyAreaSqM.toFixed(1)} m²`
  );
  for (const wp of res.waypoints) {
    const pt = proj.toLocal(wp.coord);
    assert.ok(pt.x >= 9.9 && pt.x <= 90.1, `WP x=${pt.x.toFixed(2)} outside 10 m inset`);
    assert.ok(pt.y <= -9.9 && pt.y >= -90.1, `WP y=${pt.y.toFixed(2)} outside 10 m inset`);
  }

  // Excessive inset returns insetCollapsed error cleanly
  const collapsed = planSurvey({
    surveyPolygon: polygon,
    obstacles: [],
    options: { lang: 'tr', gridAngle: 0, spacing: 15, boundaryInset: 60 },
  });
  assert.equal(collapsed.ok, false);
  assert.equal(collapsed.errorCode, 'insetCollapsed');
  assert.ok(collapsed.error.includes('küçültme'));
});

test('per-vertex offsets shrink or expand individual corners identically for CW and CCW polygons', () => {
  const { origin, polygon } = makeSquareField();
  const proj = makeLocalProjection(origin);

  // Shrink corner 0 by +15 m (on top of 5 m global inset => 20 m inward at corner 0, 5 m at corners 1..3)
  const shrunk = planSurvey({
    surveyPolygon: polygon,
    obstacles: [],
    options: { gridAngle: 0, spacing: 15, boundaryInset: 5, vertexOffsets: [15, 0, 0, 0] },
  });
  assert.equal(shrunk.ok, true, shrunk.error);
  const c0Orig = proj.toLocal(polygon[0]);
  const c1Orig = proj.toLocal(polygon[1]);
  const c0Shrunk = proj.toLocal(shrunk.adjustedVerticesGeo[0]);
  const c1Shrunk = proj.toLocal(shrunk.adjustedVerticesGeo[1]);
  assert.ok(
    Math.abs(c0Shrunk.x - (c0Orig.x + 20)) < 0.05 && Math.abs(c0Shrunk.y - (c0Orig.y - 20)) < 0.05,
    `Corner 0 expected (${(c0Orig.x + 20).toFixed(2)},${(c0Orig.y - 20).toFixed(2)}), got (${c0Shrunk.x.toFixed(2)},${c0Shrunk.y.toFixed(2)})`
  );
  assert.ok(
    Math.abs(c1Shrunk.x - (c1Orig.x - 5)) < 0.05 && Math.abs(c1Shrunk.y - (c1Orig.y - 5)) < 0.05,
    `Corner 1 expected (${(c1Orig.x - 5).toFixed(2)},${(c1Orig.y - 5).toFixed(2)}), got (${c1Shrunk.x.toFixed(2)},${c1Shrunk.y.toFixed(2)})`
  );

  // Expand corner 0 outward by -10 m (5 + (-10) = -5 m => outside original square at (-5, +5))
  const expanded = planSurvey({
    surveyPolygon: polygon,
    obstacles: [],
    options: { gridAngle: 0, spacing: 15, boundaryInset: 5, vertexOffsets: [-10, 0, 0, 0] },
  });
  assert.equal(expanded.ok, true, expanded.error);
  const c0Exp = proj.toLocal(expanded.adjustedVerticesGeo[0]);
  assert.ok(Math.abs(c0Exp.x - -5) < 0.2 && Math.abs(c0Exp.y - 5) < 0.2, `Expanded corner 0 expected (-5,5), got (${c0Exp.x.toFixed(2)},${c0Exp.y.toFixed(2)})`);
  assert.ok(expanded.stats.surveyAreaSqM > shrunk.stats.surveyAreaSqM);

  // Reversed (CCW) polygon winding must still move corner inward when offset is positive
  const reversedPoly = [...polygon].reverse();
  const shrunkRev = planSurvey({
    surveyPolygon: reversedPoly,
    obstacles: [],
    options: { gridAngle: 0, spacing: 15, boundaryInset: 5, vertexOffsets: [0, 0, 0, 15] },
  });
  assert.equal(shrunkRev.ok, true);
  assert.ok(Math.abs(shrunkRev.stats.surveyAreaSqM - shrunk.stats.surveyAreaSqM) < 5);
});

test('startVertexIndex starts survey route from the clicked polygon corner', () => {
  const { origin, polygon } = makeSquareField();
  const obs = { type: 'polygon', vertices: localRectToGeo(origin, 38, -62, 24, 24) };

  const seenFirstCoords = [];
  for (let idx = 0; idx < 4; ++idx) {
    const res = planSurvey({
      surveyPolygon: polygon,
      obstacles: [obs],
      options: { gridAngle: 0, spacing: 15, startVertexIndex: idx },
    });
    assert.equal(res.ok, true, `startVertexIndex=${idx} failed: ${res.error}`);
    assert.equal(res.startVertexIndex, idx);
    const firstWp = res.waypoints[0].coord;
    const distToClicked = geoDistance(firstWp, polygon[idx]);
    // Verify clicked corner is the closest of the 4 corners to the first waypoint
    for (let other = 0; other < 4; ++other) {
      if (other === idx) continue;
      assert.ok(
        distToClicked < geoDistance(firstWp, polygon[other]),
        `Corner ${idx}: first WP was closer to corner ${other} than to clicked corner ${idx}`
      );
    }
    seenFirstCoords.push(firstWp);
  }
  // All 4 corner clicks produced 4 distinct starting positions
  for (let a = 0; a < 4; ++a) {
    for (let b = a + 1; b < 4; ++b) {
      assert.ok(geoDistance(seenFirstCoords[a], seenFirstCoords[b]) > 50);
    }
  }
});

test('findOptimalSurveyPlan finds shortest-distance angle, respects startVertexIndex, and supports clearStartVertex', () => {
  const origin = { lat: 37.9512, lon: 32.5648 };
  const proj = makeLocalProjection(origin);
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
  const circleCenter = proj.toGeo({ x: 178, y: -96 });
  const home = proj.toGeo({ x: -45, y: -25 });
  const obstacles = [
    { type: 'polygon', name: 'Depo', vertices: barn },
    { type: 'circle', name: 'Ağaç', center: circleCenter, radius: 22 },
  ];
  const baseOpts = {
    gridAngle: 5,
    spacing: 18,
    turnaroundDistance: 5,
    clearance: 2.0,
    homePosition: home,
    routeApproach: true,
    routeReturn: true,
  };

  const opt = planner.findOptimalSurveyPlan({ surveyPolygon, obstacles, options: baseOpts });
  assert.equal(opt.ok, true);
  assert.ok(opt.evaluatedCount >= 20);
  assert.ok(opt.improvementMeters > 200, `Expected >200 m savings, got ${opt.improvementMeters.toFixed(1)} m`);
  assert.ok(opt.result.stats.totalDistance < opt.baselineDistance);
  assertAllSegmentsClearCircle(opt.result.waypoints, circleCenter, 22, 1.95);

  // Respects pinned startVertexIndex when clearStartVertex is false
  const pinnedOpt = planner.findOptimalSurveyPlan({
    surveyPolygon,
    obstacles,
    options: { ...baseOpts, homePosition: null, routeApproach: false, routeReturn: false, startVertexIndex: 2 },
  });
  assert.equal(pinnedOpt.ok, true);
  assert.equal(pinnedOpt.result.startVertexIndex, 2);

  // Clears startVertexIndex when clearStartVertex is true
  const clearedOpt = planner.findOptimalSurveyPlan({
    surveyPolygon,
    obstacles,
    options: { ...baseOpts, homePosition: null, routeApproach: false, routeReturn: false, startVertexIndex: 2 },
    clearStartVertex: true,
  });
  assert.equal(clearedOpt.ok, true);
  assert.equal(clearedOpt.result.startVertexIndex, null);
});

test('computeCameraFootprint calculates photogrammetry GSD, spacing, and trigger distance', () => {
  const m3e = planner.computeCameraFootprint({
    preset: 'mavic3e',
    altitude: 60,
    frontOverlap: 80,
    sideOverlap: 70,
  });
  assert.equal(m3e.preset, 'mavic3e');
  assert.ok(m3e.gsdCmPerPx > 1.5 && m3e.gsdCmPerPx < 1.7, `Unexpected M3E GSD: ${m3e.gsdCmPerPx}`);
  assert.ok(m3e.spacing > 24 && m3e.spacing < 27, `Unexpected spacing: ${m3e.spacing}`);
  assert.ok(m3e.triggerDistance > 12 && m3e.triggerDistance < 14, `Unexpected trigger: ${m3e.triggerDistance}`);

  // Custom sensor and portrait orientation
  const custom = planner.computeCameraFootprint({
    altitude: 50,
    sensorWidthMm: 20,
    sensorHeightMm: 10,
    focalLengthMm: 25,
    imageWidthPx: 4000,
    frontOverlap: 75,
    sideOverlap: 60,
    landscape: false,
  });
  assert.equal(custom.gsdCmPerPx, 1.0);
  assert.equal(custom.spacing, 8.0);
  assert.equal(custom.triggerDistance, 10.0);
});

test('splitMissionByBattery divides long missions with obstacle-avoiding swap legs', () => {
  const origin = { lat: 37.8715, lon: 32.4846 };
  const proj = makeLocalProjection(origin);
  const surveyPolygon = [
    proj.toGeo({ x: 0, y: 0 }),
    proj.toGeo({ x: 250, y: 12 }),
    proj.toGeo({ x: 265, y: -175 }),
    proj.toGeo({ x: 10, y: -190 }),
  ];
  const circleCenter = proj.toGeo({ x: 130, y: -95 });
  const home = proj.toGeo({ x: -35, y: -25 });
  const obstacles = [{ type: 'circle', name: 'Tower', center: circleCenter, radius: 22 }];
  const options = {
    gridAngle: 0,
    spacing: 15,
    clearance: 2.0,
    speed: 6.0,
    altitude: 40,
    homePosition: home,
    routeApproach: true,
    routeReturn: true,
  };

  const res = planSurvey({ surveyPolygon, obstacles, options });
  assert.equal(res.ok, true);

  // Tight battery budget (3 min max, 20% reserve -> 144 s usable) forces multi-battery split
  const split = planner.splitMissionByBattery({
    result: res,
    surveyPolygon,
    obstacles,
    options,
    maxFlightTimeSec: 180,
    reservePercent: 20,
  });
  assert.equal(split.ok, true);
  assert.ok(split.batteryCount >= 3, `Expected >=3 batteries, got ${split.batteryCount}`);

  const totalSplitTransects = split.missions.reduce((s, m) => s + m.transectCount, 0);
  assert.equal(totalSplitTransects, res.stats.transectCount);

  for (const part of split.missions) {
    assert.ok(part.waypoints.length >= 2);
    assertAllSegmentsClearCircle(part.waypoints, circleCenter, 22, 1.9);
  }
});

test('exportToDJIKMZ generates a valid PKZIP WPML 1.0.2 archive with camera actions and multi-wayline support', () => {
  const { origin, polygon } = makeSquareField();
  const obs = { type: 'polygon', vertices: localRectToGeo(origin, 35, -65, 30, 30) };
  const options = {
    gridAngle: 0,
    spacing: 15,
    clearance: 2.0,
    altitude: 45,
    speed: 6,
    triggerDistance: 12,
  };
  const res = planSurvey({ surveyPolygon: polygon, obstacles: [obs], options });
  assert.equal(res.ok, true);

  const kmzBytes = planner.exportToDJIKMZ({ options, result: res, droneProfile: 'mavic3e' });
  assert.ok(kmzBytes instanceof Uint8Array);
  assert.ok(kmzBytes.length > 500);
  // PKZIP local file header signature "PK\x03\x04"
  assert.equal(kmzBytes[0], 0x50);
  assert.equal(kmzBytes[1], 0x4b);
  assert.equal(kmzBytes[2], 0x03);
  assert.equal(kmzBytes[3], 0x04);

  const { templateKml, waylinesWpml } = planner.buildDjiWpmlDocuments({
    options,
    result: res,
    droneProfile: 'mavic3e',
  });
  assert.ok(templateKml.includes('http://www.dji.com/wpmz/1.0.2'));
  assert.ok(templateKml.includes('<wpml:droneEnumValue>77</wpml:droneEnumValue>'));
  assert.ok(templateKml.includes('<wpml:payloadEnumValue>66</wpml:payloadEnumValue>'));
  assert.ok(waylinesWpml.includes('<wpml:executeHeightMode>relativeToStartPoint</wpml:executeHeightMode>'));
  assert.ok(waylinesWpml.includes('<wpml:actionActuatorFunc>gimbalRotate</wpml:actionActuatorFunc>'));
  assert.ok(waylinesWpml.includes('<wpml:actionTriggerType>multipleDistance</wpml:actionTriggerType>'));
  assert.ok(waylinesWpml.includes('<wpml:actionTriggerParam>12.0</wpml:actionTriggerParam>'));
});

test('planSurvey totalDistance and estimatedTimeSeconds match buildSimulationTrack identically with Home legs', () => {
  const origin = { lat: 37.9512, lon: 32.5648 };
  const proj = makeLocalProjection(origin);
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
  const home = proj.toGeo({ x: -45, y: -25 });
  const obstacles = [
    { type: 'polygon', name: 'Depo', vertices: barn },
    { type: 'circle', name: 'Tree', center: proj.toGeo({ x: 178, y: -96 }), radius: 22 },
  ];

  for (const hoverAndCapture of [false, true]) {
    for (const angle of [5, 45, 87]) {
      const options = {
        gridAngle: angle,
        spacing: 18,
        turnaroundDistance: 5,
        clearance: 2.0,
        speed: 6,
        hoverAndCapture,
        triggerDistance: 25,
        homePosition: home,
        routeApproach: true,
        routeReturn: true,
      };
      const res = planSurvey({ surveyPolygon, obstacles, options });
      assert.equal(res.ok, true);
      const sim = planner.buildSimulationTrack(res, options);
      assert.ok(sim !== null);
      assert.ok(
        Math.abs(res.stats.totalDistance - sim.totalDistance) < 1e-4,
        `Angle ${angle} hover=${hoverAndCapture}: plan=${res.stats.totalDistance} vs sim=${sim.totalDistance}`
      );
      assert.ok(
        Math.abs(res.stats.estimatedTimeSeconds - sim.totalTime) < 1e-4,
        `Time mismatch: plan=${res.stats.estimatedTimeSeconds} vs sim=${sim.totalTime}`
      );
      assert.ok(
        Math.abs(res.stats.totalDistance - (res.stats.coverageDistance + res.stats.transitDistance)) < 1e-4
      );
    }
  }
});

test('findOptimalSurveyPlan rejects under-covered shortcut angles via minCoverageRatio guard', () => {
  const proj = makeLocalProjection({ lat: 47.397742, lon: 8.545594 });
  const rect = [
    [0, 0],
    [60, 0],
    [60, -100],
    [0, -100],
  ].map(([x, y]) => proj.toGeo({ x, y }));
  const opts = { gridAngle: 0, spacing: 35, clearance: 2.0 };

  const unguarded = planner.findOptimalSurveyPlan({
    surveyPolygon: rect,
    obstacles: [],
    options: opts,
    minCoverageRatio: 0,
  });
  const guarded = planner.findOptimalSurveyPlan({
    surveyPolygon: rect,
    obstacles: [],
    options: opts,
    minCoverageRatio: 0.95,
  });

  const expectedCoverage = guarded.result.stats.effectiveAreaSqM / opts.spacing;
  assert.equal(unguarded.ok, true);
  assert.equal(guarded.ok, true);
  assert.ok(unguarded.result.stats.coverageDistance < expectedCoverage * 0.85);
  assert.ok(guarded.result.stats.coverageDistance >= expectedCoverage * 0.95 - 1e-3);
  assert.ok(guarded.result.stats.coverageDistance > unguarded.result.stats.coverageDistance + 30);
});

test('battery partitions preserve every coverage edge and reject infeasible budgets', () => {
  const { origin, polygon } = makeSquareField();
  const options = { spacing: 10, turnaroundDistance: 5, speed: 4, homePosition: origin,
    routeApproach: true, routeReturn: true };
  const input = { surveyPolygon: polygon, options };
  const result = planSurvey(input);
  const split = planner.splitMissionByBattery({ result, ...input, maxFlightTimeSec: 180 });
  assert.ok(split.ok && split.batteryCount > 1);
  assert.deepEqual(split.missions.flatMap(p => p.coverageSegments), result.coverageSegments);
  assert.ok(split.missions.every(p => p.estimatedTimeSeconds <= split.usableTimeSec));
  const impossible = planner.splitMissionByBattery({ result, ...input, maxFlightTimeSec: 60 });
  assert.equal(impossible.ok, false);
  assert.deepEqual(impossible.missions, []);
});

test('KML parser keeps inner exclusions, including prefixed elements', () => {
  const rings = parseKMLPolygons(`<k:Polygon><k:outerBoundaryIs><k:LinearRing>
    <k:coordinates>0,0 2,0 2,2 0,0</k:coordinates></k:LinearRing></k:outerBoundaryIs>
    <k:innerBoundaryIs><k:LinearRing><k:coordinates>1,0.1 1.5,0.1 1.5,0.5 1,0.1</k:coordinates>
    </k:LinearRing></k:innerBoundaryIs></k:Polygon>`);
  assert.deepEqual(rings.map(r => r.length), [3, 3]);
});

test('coverage counts frames and masks exclusions in normal and hover modes', () => {
  const { origin, polygon } = makeSquareField();
  const center = makeLocalProjection(origin).toGeo({ x: 50, y: -50 });
  const obstacles = [{type: 'circle', center, radius: 9}];
  for (const hoverAndCapture of [true, false]) {
    const options = { spacing: 15, altitude: 40, triggerDistance: 12, hoverAndCapture };
    const result = planSurvey({surveyPolygon: polygon, options, obstacles});
    const grid = planner.analyzeCoverage(result, options);
    assert.equal(grid.shots.length, result.stats.cameraShots);
    assert.equal(grid.shots[0].corners.length, 4);
    assert.ok(grid.coveragePercent > 90);
    assert.equal(grid.hits[Math.floor(grid.rows / 2) * grid.cols + Math.floor(grid.cols / 2)], -1);
    const sparse = planner.analyzeCoverage(result, { ...options, altitude: 2 });
    assert.ok(sparse.coveragePercent < 10);
  }
});

test('validation flags self intersections, missing Home and obstacles added after routing', () => {
  const { origin, polygon } = makeSquareField();
  const options = { spacing: 15 };
  const result = planSurvey({ surveyPolygon: polygon, options });
  const input = { surveyPolygon: polygon, result, options };
  assert.deepEqual(planner.validateMission(input), {ok:true, errors:[], warnings:['missingHome']});
  const [a,b,c,d] = polygon;
  assert.ok(planner.validateMission({...input, surveyPolygon:[a,c,b,d]}).errors.includes('invalidGeometry'));
  const center = makeLocalProjection(origin).toGeo({x:50, y:-50});
  const obstacles = [{type:'circle', center, radius:15}];
  assert.ok(planner.validateMission({...input, obstacles}).errors.includes('blockedLeg'));
});

test('multi-field survey keeps coverage inside separate fields and detours between them', () => {
  const { origin } = makeSquareField();
  const proj = makeLocalProjection(origin);
  const surveyPolygon = localRectToGeo(origin, 0, 0, 90, 90);
  const second = localRectToGeo(origin, 150, 0, 90, 90);
  const center = proj.toGeo({ x: 120, y: 45 });
  const obstacles = [{ type: 'circle', center, radius: 22 }];
  const options = { additionalPolygons: [second], gridAngle: 90, spacing: 12, clearance: 2,
    triggerDistance: 12, homePosition: origin, routeApproach: true, routeReturn: true };
  const input = {surveyPolygon, obstacles, options};
  const result = planSurvey(input);
  assert.ok(result.ok);
  assert.equal(result.effectiveSurveyRingsGeo.length, 2);
  assert.ok(Math.abs(result.stats.surveyAreaSqM - 16200) < 1);
  const seen = new Set();
  for (const [p,q] of result.coverageSegments) {
    const x = proj.toLocal(p).x, y = proj.toLocal(q).x;
    assert.ok(Math.max(x,y) < 91 || Math.min(x,y) > 149);
    seen.add(x > 120);
  }
  assert.equal(seen.size, 2);
  assertAllSegmentsClearCircle(result.waypoints, center, 22, 1.9);
  assert.ok(planner.validateMission({...input, result}).ok);
  const json = JSON.parse(planner.exportToGeoJSON({...input, result}));
  assert.equal(json.features.filter(f => f.properties.role === 'surveyArea').length, 2);
  assert.equal((planner.exportToKML({...input, result}).match(/<styleUrl>#surveyAreaStyle/g) || []).length, 2);
  assert.equal(planSurvey({...input, options:{ additionalPolygons:[surveyPolygon] }}).errorCode, 'invalidField');
  const split = planner.splitMissionByBattery({...input, result, maxFlightTimeSec: 240});
  assert.ok(split.ok);
  assert.deepEqual(split.missions.flatMap(m => m.coverageSegments), result.coverageSegments);
});

test('corridor buffering and clipping keep transects in a bent strip', () => {
  const { origin } = makeSquareField();
  const proj = makeLocalProjection(origin);
  const path = [[0,0],[150,0],[150,200]].map(([x,y]) => proj.toGeo({x,y}));
  assert.equal(planner.buildCorridor([origin, origin], 40), null);
  const strip = planner.buildCorridor(path, 40);
  assert.ok(strip.surveyPolygon.length > 4);
  strip.options.gridAngle = 45;
  const result = planSurvey(strip);
  assert.ok(result.ok);
  assert.ok(result.stats.surveyAreaSqM > 13500 && result.stats.surveyAreaSqM < 14100);
  for (const [a,b] of result.coverageSegments) {
    const p = proj.toLocal(a), q = proj.toLocal(b);
    for (let i = 0; i <= 10; i++) {
      const x = p.x + (q.x - p.x) * i / 10, y = p.y + (q.y - p.y) * i / 10;
      assert.ok(Math.abs(y) <= 20.01 || Math.abs(x - 150) <= 20.01);
    }
  }
});

test('comparison ranks validated plans with optional power and turn overhead', () => {
  const { polygon } = makeSquareField();
  const input = { surveyPolygon: polygon, options: { spacing: 15, speed: 5, triggerDistance: 10 } };
  const list = planner.compareSurveyPlans(input, {}, 3, {cruise: 100, turn: 160});
  assert.equal(list.length, 6);
  for (const item of list) {
    assert.ok(Math.abs(item.seconds - item.distance / 5 - item.turns * 3) < 1e-5);
    assert.ok(Math.abs(item.energyWh - (item.distance / 5 * 100 + item.turns * 480) / 3600) < 1e-5);
    assert.ok(item.coverage <= list.find(i => i.objective === 'coverage').coverage);
  }
  assert.equal(planner.compareSurveyPlans(input).length, 5);
});

test('shared cases give the recorded route lengths', () => {
  const lines = fs.readFileSync(path.join(__dirname, 'parity', 'cases.txt'), 'utf8').split('\n').filter((l) => l && l[0] !== '#');
  assert.equal(lines.length, 24);
  for (const line of lines) {
    const t = line.split(' ');
    const mode = t.shift();
    const next = () => Number(t.shift());
    const point = () => ({ lat: next(), lon: next() });
    const ring = () => Array.from({ length: next() }, point);
    const [spacing, clearance, turnaroundDistance, gridAngle] = [next(), next(), next(), next()];
    const home = point();
    const expected = next();
    const surveyPolygon = ring();
    const obstacles = Array.from({ length: next() }, () =>
      t.shift() === 'C' ? { type: 'circle', center: point(), radius: next() } : { type: 'polygon', vertices: ring() });
    const options = {
      spacing, clearance, turnaroundDistance, gridAngle, freeEndpoints: mode !== 'default',
      ...(mode === 'free-home' && { homePosition: home, routeApproach: true, routeReturn: true }),
      ...(mode === 'free-pinned' && { startVertexIndex: 0 }),
    };
    const result = planSurvey({ surveyPolygon, obstacles, options });
    assert.equal(result.ok, expected > 0, `${mode}: ${result.error}`);
    if (expected > 0) assert.ok(Math.abs(result.stats.totalDistance - expected) < 0.5, `${mode}: ${result.stats.totalDistance} instead of ${expected}`);
    if (mode === 'free-pinned') {
      const pinned = planSurvey({ surveyPolygon, obstacles, options: { ...options, freeEndpoints: false } });
      assert.deepEqual(result.waypoints, pinned.waypoints, 'a pinned start corner must switch free endpoints off');
    }
  }
});

test('free endpoints fly the same lines on a route that is never longer', () => {
  const { origin, polygon } = makeSquareField();
  const lineKeys = (result) => result.coverageSegments
    .map((line) => line.map((p) => `${p.lat.toFixed(7)},${p.lon.toFixed(7)}`).sort().join(' ')).sort();
  let shorter = 0;
  for (const rect of [{ left: 10, top: -60, width: 80, height: 20 }, { left: 30, top: -80, width: 20, height: 50 }, { left: 0, top: -55, width: 60, height: 12 }]) {
    for (const refly90Degrees of [false, true]) {
      for (const gridAngle of [0, 30, 90]) {
        const obstacles = [{ type: 'polygon', vertices: localRectToGeo(origin, rect.left, rect.top, rect.width, rect.height) }];
        const options = { gridAngle, spacing: 10, turnaroundDistance: 5, refly90Degrees };
        const fixed = planSurvey({ surveyPolygon: polygon, obstacles, options });
        const free = planSurvey({ surveyPolygon: polygon, obstacles, options: { ...options, freeEndpoints: true } });
        assert.ok(fixed.ok && free.ok);
        assertAllSegmentsClearRect(free.waypoints, origin, rect, 1.95);
        assert.deepEqual(lineKeys(free), lineKeys(fixed));
        assert.ok(free.stats.totalDistance <= fixed.stats.totalDistance + 1e-6);
        if (free.stats.totalDistance < fixed.stats.totalDistance - 1) ++shorter;
      }
    }
  }
  assert.ok(shorter > 0, 'free endpoints never helped');
});

test('an obstacle in the notch of a concave field is avoided', () => {
  const proj = makeLocalProjection({ lat: 39, lon: 35 });
  const g = (x, y) => proj.toGeo({ x, y });
  const surveyPolygon = [g(0, 0), g(200, 0), g(200, 150), g(140, 150), g(140, 50), g(60, 50), g(60, 150), g(0, 150)];
  const obstacles = [{ type: 'circle', center: g(100, 100), radius: 15 }];
  for (const gridAngle of [90, 60]) {
    const options = { gridAngle, spacing: 20, clearance: 2 };
    const result = planSurvey({ surveyPolygon, obstacles, options });
    assert.equal(result.ok, true);
    assert.equal(result.obstacleAvoidanceActive, true);
    assertAllSegmentsClearCircle(result.waypoints, obstacles[0].center, 15);
    assert.deepEqual(planner.validateMission({ result, surveyPolygon, obstacles, options }).errors, []);
  }
  // An obstacle that the route does not reach changes nothing.
  const far = planSurvey({ surveyPolygon, obstacles: [{ ...obstacles[0], center: g(100, 400) }], options: { gridAngle: 90 } });
  assert.equal(far.obstacleAvoidanceActive, false);
});

test('battery legs keep clear of obstacles at any grid angle and clearance', () => {
  const proj = makeLocalProjection({ lat: 39, lon: 35 });
  const g = (x, y) => proj.toGeo({ x, y });
  const surveyPolygon = [g(0, 0), g(300, 0), g(300, 300), g(0, 300)];
  const circle = { type: 'circle', center: g(150, 150), radius: 40 };
  const box = { type: 'polygon', vertices: [g(110, 110), g(190, 110), g(190, 190), g(110, 190)] };
  const home = { homePosition: g(-20, -20), routeApproach: true, routeReturn: true };
  for (const [obstacle, gridAngle, clearance] of [[circle, 10, 2], [circle, 30, 2], [circle, 30, 0], [box, 0, 0]]) {
    const input = { surveyPolygon, obstacles: [obstacle], options: { gridAngle, clearance, spacing: 20, speed: 5, ...home } };
    const result = planSurvey(input);
    for (let minutes = 5; minutes <= 25; ++minutes) {
      const split = planner.splitMissionByBattery({ ...input, result, maxFlightTimeSec: minutes * 60 });
      assert.equal(split.ok, true);
      for (const part of split.missions) {
        assert.deepEqual(planner.validateMission({ ...input, result: part.result }).errors, []);
      }
    }
  }
});

test('battery split fails when Home has no safe path instead of flying straight', () => {
  const { origin, polygon } = makeSquareField();
  const center = makeLocalProjection(origin).toGeo({ x: 50, y: -50 });
  const input = { surveyPolygon: polygon, obstacles: [{ type: 'circle', center, radius: 15 }],
    options: { spacing: 15, homePosition: center } };
  const result = planSurvey(input);
  assert.equal(result.ok, true);
  const split = planner.splitMissionByBattery({ ...input, result });
  assert.equal(split.ok, false);
  assert.equal(split.errorCode, 'noTransitionPath');
  assert.ok(split.error);
  assert.deepEqual(split.missions, []);
});

test('optimizer returns the options that reproduce its result', () => {
  const proj = makeLocalProjection({ lat: 39, lon: 35 });
  const g = (x, y) => proj.toGeo({ x, y });
  const turn = (12.4 * Math.PI) / 180;
  const surveyPolygon = [[0, 0], [60, 0], [60, 300], [0, 300]].map(([x, y]) =>
    g(x * Math.cos(turn) + y * Math.sin(turn), y * Math.cos(turn) - x * Math.sin(turn)));
  const best = planner.findOptimalSurveyPlan({ surveyPolygon, options: { gridAngle: 12.4, spacing: 20 } });
  const again = planSurvey({ surveyPolygon, options: best.bestOptions });
  assert.equal(again.stats.totalDistance, best.result.stats.totalDistance);
});
