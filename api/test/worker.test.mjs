import assert from 'node:assert/strict';
import test from 'node:test';
import { DOMParser } from '@xmldom/xmldom';
import planner from '../../planner.js';
import { handle } from '../handler.js';
import { spec } from '../spec.js';

function call(path, init, limiter) {
  return handle(new Request('https://example.org' + path, init), planner, DOMParser, limiter);
}
function post(body, action = 'plan') {
  return call('/v1/' + action, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
}
const example = operation => operation.post.requestBody.content['application/json'].example;
const sample = example(spec.paths['/v1/plan']);
const surveyPolygon = sample.surveyPolygon;
const coordinates = [...surveyPolygon, surveyPolygon[0]].map(([lat, lon]) => [lon, lat]);
const kml = '<kml xmlns="http://www.opengis.net/kml/2.2"><Placemark><Polygon><outerBoundaryIs><LinearRing><coordinates>' +
  coordinates.join(' ') + '</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark></kml>';

test('all OpenAPI examples execute and return the documented result', async () => {
  const schema = await (await call('/openapi.json')).json();
  assert.equal(Object.keys(schema.paths).length, 9);
  for (const [path, operation] of Object.entries(schema.paths)) {
    const res = operation.get ? await call(path) : await post(example(operation), operation.post.operationId);
    assert.equal(res.status, 200, path);
    assert.equal(res.headers.get('Access-Control-Allow-Origin'), '*');
    const value = await res.json();
    if (path === '/v1/coverage') assert.equal(value.hits.length, value.cols * value.rows);
    if (path === '/v1/validate') assert.equal(value.ok, true);
    if (path === '/v1/battery') assert.ok(value.batteryCount > 1);
    if (path === '/v1/optimize') assert.ok(Number.isFinite(value.optimalAngle));
    if (path === '/v1/convert') assert.equal(value.type, 'FeatureCollection');
  }
});

test('JSON, native planner input, GeoJSON and KML have the same coordinate order after import', async () => {
  const points = surveyPolygon.map(([lat, lon]) => ({ lat, lon }));
  const local = planner.planSurvey({ surveyPolygon: points });
  const routes = [
    await post({ surveyPolygon }),
    await post({ surveyPolygon: points, options: { spacing: 20 } }),
    await post({ type: 'Polygon', coordinates: [coordinates] }),
    await call('/v1/plan', { method: 'POST', headers: { 'Content-Type': 'application/vnd.google-earth.kml+xml' }, body: kml }),
  ];
  for (const res of routes) {
    const data = await res.json();
    assert.equal(data.totalDistance, local.stats.totalDistance);
    assert.deepEqual(data.route.features[0].geometry.coordinates[0], coordinates);
  }
});

test('multipart KML to optimized KMZ includes the selected altitude and both DJI files', async () => {
  const body = new FormData();
  body.set('file', new Blob([kml]), 'survey.kml');
  body.set('altitude', '62');
  body.set('optimize', 'true');
  body.set('format', 'kmz');
  const res = await call('/v1/plan', { method: 'POST', body });
  assert.equal(res.status, 200);
  assert.match(res.headers.get('content-disposition'), /survey.kmz/);
  const zip = await res.text();
  assert.ok(zip.startsWith('PK'));
  assert.match(zip, /wpmz\/template.kml/);
  assert.match(zip, /wpmz\/waylines.wpml/);
  assert.match(zip, /<wpml:executeHeight>62/);
});

test('exclusion holes and reimported KML preserve obstacles', async () => {
  const hole = [[32.8508,39.9204],[32.8508,39.9206],[32.8512,39.9206],[32.8512,39.9204],[32.8508,39.9204]];
  const res = await post({ type: 'Polygon', coordinates: [coordinates, hole] });
  const data = await res.json();
  assert.equal(data.route.features[1].properties.role, 'obstacle');
  const exported = await (await post({ ...sample, format: 'kml' })).text();
  const kmlRes = await call('/v1/plan', { method: 'POST', headers: { 'Content-Type': 'application/vnd.google-earth.kml+xml' }, body: exported });
  const value = await kmlRes.json();
  assert.equal(value.route.features.filter(f => f.properties.role === 'obstacle').length, 1);
  assert.equal((await (await post({ ...sample, format: 'plan' })).json()).fileType, 'Plan');
});

test('invalid geometry, unknown options, oversized and malformed input cannot produce a mission', async () => {
  for (const body of [null, {}, { surveyPolygon: [[1, 2]] }, { ...sample, altitude: -1 }, { ...sample, spacing: '1' },
    { ...sample, gridAngle: 1e100 }, { ...sample, obstacles: [{ type: 'typo' }] },
    { ...sample, options: { gridAngl: 7 } }, { ...sample, obstacles: null }, { ...sample, optimize: 'false' }]) {
    assert.equal((await post(body)).status, 400, JSON.stringify(body));
  }
  assert.equal((await post({ ...sample, boundaryInset: 200 })).status, 422);
  assert.equal((await post('A'.repeat(524288))).status, 413);
  assert.equal((await call('/v1/plan', { method: 'POST', body: 'abc' })).status, 415);
  for (const body of ['<!DOCTYPE kml>' + kml, '<kml><Polygon>', kml.replace('32.85', 'NaN')]) {
    const res = await call('/v1/plan', { method: 'POST', headers: { 'Content-Type': 'application/vnd.google-earth.kml+xml' }, body });
    assert.equal(res.status, 400);
  }
});

test('method, preflight, route and rate limits', async () => {
  assert.equal((await call('/v1/plan')).status, 405);
  assert.equal((await call('/unknown')).status, 404);
  assert.equal((await call('/v1/plan', { method: 'OPTIONS' })).status, 204);
  const res = await call('/v1/plan', { method: 'POST' }, { limit: () => ({ success: false }) });
  assert.equal(res.status, 429);
  assert.equal(res.headers.get('retry-after'), '60');
});
