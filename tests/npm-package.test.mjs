import test from 'node:test';
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';

import defaultExport, {
  planSurvey,
  findOptimalSurveyPlan,
  computeCameraFootprint,
  splitMissionByBattery,
  exportToDJIKMZ,
  exportToKML,
  exportToQGCPlan,
  exportToGeoJSON,
  makeLocalProjection,
} from '../index.mjs';

const require = createRequire(import.meta.url);
const cjsExport = require('../index.cjs');

test('npm ESM and CJS entrypoints expose identical API without manual ClipperLib setup', () => {
  assert.equal(typeof planSurvey, 'function');
  assert.equal(typeof findOptimalSurveyPlan, 'function');
  assert.equal(typeof computeCameraFootprint, 'function');
  assert.equal(typeof splitMissionByBattery, 'function');
  assert.equal(typeof exportToDJIKMZ, 'function');
  assert.equal(typeof defaultExport.planSurvey, 'function');
  assert.equal(cjsExport.planSurvey, planSurvey);

  const proj = makeLocalProjection({ lat: 47.397742, lon: 8.545594 });
  const surveyPolygon = [
    [0, 0],
    [100, 0],
    [100, -100],
    [0, -100],
  ].map(([x, y]) => proj.toGeo({ x, y }));
  const obs = {
    type: 'polygon',
    vertices: [
      [35, -35],
      [65, -35],
      [65, -65],
      [35, -65],
    ].map(([x, y]) => proj.toGeo({ x, y })),
  };

  const fp = computeCameraFootprint({ preset: 'mavic3e', altitude: 50, frontOverlap: 80, sideOverlap: 70 });
  const res = planSurvey({
    surveyPolygon,
    obstacles: [obs],
    options: { spacing: fp.spacing, triggerDistance: fp.triggerDistance, altitude: 50, clearance: 2 },
  });
  assert.equal(res.ok, true);
  assert.ok(res.waypoints.length >= 6);

  const kmz = exportToDJIKMZ({ options: { altitude: 50, triggerDistance: fp.triggerDistance }, result: res });
  assert.ok(kmz instanceof Uint8Array && kmz[0] === 0x50 && kmz[1] === 0x4b);
  assert.ok(exportToKML({ surveyPolygon, obstacles: [obs], options: { altitude: 50 }, result: res }).includes('<kml'));
  assert.ok(JSON.parse(exportToQGCPlan({ surveyPolygon, obstacles: [obs], options: { altitude: 50 }, result: res })).fileType === 'Plan');
  assert.ok(JSON.parse(exportToGeoJSON({ surveyPolygon, obstacles: [obs], options: { altitude: 50 }, result: res })).type === 'FeatureCollection');
});
