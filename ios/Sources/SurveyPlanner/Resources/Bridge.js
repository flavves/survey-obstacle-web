// The Swift boundary passes JSON as data, never executable source.
function runMission(request) {
  'use strict';
  const P = globalThis.SurveyObstaclePlanner;
  const { action, mission, line, width } = JSON.parse(request);
  const options = { ...mission.options, homePosition: mission.homePosition,
    vertexOffsets: mission.vertexOffsets, lang: 'tr' };
  const input = { surveyPolygon: mission.surveyPolygon, obstacles: mission.obstacles, options, name: mission.name };
  const camera = P.computeCameraFootprint({
    ...(mission.camera.preset === 'custom' ? mission.camera : { preset: mission.camera.preset }),
    altitude: options.altitude, frontOverlap: mission.camera.frontOverlap, sideOverlap: mission.camera.sideOverlap,
  });
  const fail = error => JSON.stringify({ error });
  if (action === 'camera') return JSON.stringify({camera});
  if (action === 'corridor') {
    const strip = P.buildCorridor(line, width);
    return strip ? JSON.stringify({ polygon: strip.surveyPolygon, angle: strip.options.gridAngle }) :
      fail('Koridor oluşturulamadı. Çizgiyi ve genişliği kontrol edin.');
  }
  if (action === 'optimize') {
    const best = P.findOptimalSurveyPlan(input);
    return best.ok ? JSON.stringify({ angle: best.bestAngle, entry: best.bestEntryPoint }) :
      fail('Bu alan için geçerli bir rota bulunamadı.');
  }
  const result = P.planSurvey(input);
  if (!result.ok) return fail(result.error);
  const messages = {
    invalidRoute: 'Rota veya uçuş parametreleri geçersiz.',
    invalidGeometry: 'Geometriyi ve kesişen kenarları kontrol edin.',
    blockedLeg: 'Rotanın bir bölümü engelle kesişiyor.',
  };
  const errors = P.validateMission({ ...input, result }).errors;
  const battery = mission.battery;
  let issue = errors.length ? (messages[errors[0]] || messages.invalidRoute) : undefined;
  let parts = [];
  if (battery.enabled && !issue) {
    if (!options.homePosition) issue = 'Batarya bölme için kalkış noktası belirleyin.';
    else if (!options.routeApproach || !options.routeReturn) issue = 'Batarya bölme için gidiş ve dönüşü açın.';
    else {
      const split = P.splitMissionByBattery({ ...input, result, maxFlightTimeSec: battery.maxMinutes * 60,
        reservePercent: battery.reservePercent });
      if (!split.ok) issue = 'Batarya bütçesi aşıldı. Süreyi ve rezervi kontrol edin.';
      else {
        parts = split.missions;
        for (const part of parts) {
          const report = P.validateMission({ ...input, result: part.result });
          if (!report.ok) issue = messages[report.errors[0]] || messages.invalidRoute;
        }
      }
    }
  }
  if (action === 'preview') {
    const coverage = P.analyzeCoverage(result, options, camera, 120);
    const routes = parts.length > 1 ? parts.map(p => p.result) : [result];
    const home = options.homePosition;
    const transit = routes.flatMap(r => {
      const legs = r.transitSegments.slice();
      if (home && r.waypoints.length > 0) {
        if (options.routeApproach) legs.push([home, r.waypoints[0].coord]);
        if (options.routeReturn) legs.push([r.waypoints[r.waypoints.length - 1].coord, home]);
      }
      return legs;
    });
    return JSON.stringify({ preview: {
      issue, camera, transit, coverage: result.coverageSegments, clearance: result.expandedObstacleRingsGeo,
      distance: routes.reduce((s, r) => s + r.stats.totalDistance, 0),
      duration: routes.reduce((s, r) => s + r.stats.estimatedTimeSeconds, 0),
      area: result.stats.effectiveAreaSqM, shots: result.stats.cameraShots,
      percent: coverage?.coveragePercent, missed: coverage?.missedAreaSqM,
      batteries: parts.map(p => p.estimatedTimeSeconds),
    }});
  }
  if (issue) return fail(issue);
  if (action === 'compare') return JSON.stringify({ alternatives: P.compareSurveyPlans(input, camera) });
  const args = { ...input, result };
  const multi = parts.length > 1;
  if (action === 'kmz') {
    const bytes = P.exportToDJIKMZ({ ...args, droneProfile: mission.djiDrone,
      batteryMissions: multi ? parts : null });
    return JSON.stringify({ binary: toBase64(bytes), suffix: 'kmz' });
  }
  const writer = { kml: P.exportToKML, plan: P.exportToQGCPlan, geojson: P.exportToGeoJSON }[action];
  if (!writer) return fail('Dosya türü desteklenmiyor.');
  if (multi) {
    const bytes = P.buildZipStore(parts.map(p => ({ name: 'battery-' + p.index + '.' + action,
      data: writer({ ...args, result: p.result }) })));
    return JSON.stringify({ binary: toBase64(bytes), suffix: 'zip' });
  }
  return JSON.stringify({ text: writer(args), suffix: action });
}

function toBase64(bytes) {
  const alphabet = 'ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/';
  let out = '';
  for (let i = 0; i < bytes.length; i += 3) {
    const n = bytes[i] << 16 | bytes[i+1] << 8 | bytes[i+2];
    out += alphabet[n >>> 18] + alphabet[n >>> 12 & 63] +
      (i+1 < bytes.length ? alphabet[n >>> 6 & 63] : '=') +
      (i+2 < bytes.length ? alphabet[n & 63] : '=');
  }
  return out;
}
