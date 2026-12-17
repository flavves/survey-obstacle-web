const test = require('node:test');
const assert = require('node:assert/strict');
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
