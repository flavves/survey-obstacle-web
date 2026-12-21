import { ApiError, check, mission, number, points, readInput } from './input.js';
import { spec } from './spec.js';

const headers = {
  'Access-Control-Allow-Origin': '*',
  'Access-Control-Allow-Methods': 'GET, POST, OPTIONS',
  'Access-Control-Allow-Headers': 'Content-Type, Accept',
  'Access-Control-Expose-Headers': 'Content-Disposition, Retry-After',
  'X-Content-Type-Options': 'nosniff',
  'Cache-Control': 'no-store',
};
const json = (data, status = 200, extra) => Response.json(data, { status, headers: { ...headers, ...extra } });

function download(body, type, extension) {
  return new Response(body, { headers: {
    ...headers, 'Content-Type': type, 'Content-Disposition': 'attachment; filename="survey.' + extension + '"',
  } });
}

function run(action, data, P) {
  check(data && typeof data === 'object' && !Array.isArray(data), 'Expected an object');
  if (action === 'corridor') {
    const corridor = P.buildCorridor(points(data.points, false), number(data.widthM, 1, 10000, 'widthM'));
    check(corridor, 'Invalid corridor', 422, 'invalidGeometry');
    return json(corridor);
  }

  const input = mission(data, P);
  const format = data.format === undefined ? (action === 'convert' ? 'geojson' : 'json') : data.format;
  check(['json', 'geojson', 'kml', 'kmz', 'plan'].includes(format), 'Unsupported format');
  check(!('optimize' in data && 'autoOptimize' in data), 'Specify optimize or autoOptimize only once');
  const optimize = 'optimize' in data ? data.optimize : data.autoOptimize;
  check(optimize === undefined || typeof optimize === 'boolean', 'Expected boolean optimize');
  const best = (action === 'optimize' || optimize) ? P.findOptimalSurveyPlan(input) : null;
  if (best) input.options = best.bestOptions;
  const result = best ? best.result : P.planSurvey(input);
  input.result = result;
  if (!result?.ok || best?.ok === false) {
    throw new ApiError(result?.error || 'No usable route', 422, result?.errorCode || 'noRoute');
  }
  check(result.waypoints.length <= 10000, 'Too many waypoints', 422, 'tooComplex');
  const validation = P.validateMission(input);
  if (action === 'validate') return json(validation);
  check(validation.ok, validation.errors.join(', '), 422, 'invalidMission');

  if (action === 'coverage') {
    check(result.stats.cameraShots <= 10000, 'Too many exposures', 422, 'tooComplex');
    const camera = data.camera ?? 'mavic3e';
    check(typeof camera === 'string' && Object.hasOwn(P.CAMERA_PRESETS, camera), 'Unknown camera preset');
    const resolution = number(data.resolution ?? 120, 32, 360, 'resolution');
    const coverage = P.analyzeCoverage(result, input.options, { preset: camera }, resolution);
    check(coverage, 'No area to analyze', 422, 'noArea');
    return json({ ...coverage, hits: Array.from(coverage.hits) });
  }
  if (action === 'battery') {
    const split = P.splitMissionByBattery({
      ...input, maxFlightTimeSec: number(data.maxFlightTimeSec ?? 900, 60, 86400, 'maxFlightTimeSec'),
      reservePercent: number(data.reservePercent ?? 20, 0, 60, 'reservePercent'),
    });
    check(split.ok, 'Could not split mission', 422, 'splitFailed');
    return json(split);
  }
  switch (format) {
    case 'kmz':
      check(data.droneProfile === undefined || (typeof data.droneProfile === 'string' &&
        Object.hasOwn(P.DJI_DRONE_PROFILES, data.droneProfile)), 'Unknown DJI profile');
      check(input.options.speed >= 1 && input.options.speed <= 15, 'DJI speed must be 1–15 m/s');
      return download(P.exportToDJIKMZ({ ...input, droneProfile: data.droneProfile }), 'application/vnd.google-earth.kmz', 'kmz');
    case 'plan': return download(P.exportToQGCPlan(input), 'application/json', 'plan');
    case 'kml': return download(P.exportToKML(input), 'application/vnd.google-earth.kml+xml', 'kml');
    case 'geojson': return download(P.exportToGeoJSON(input), 'application/geo+json', 'geojson');
    default:
      return json({
        success: true, ...result.stats, optimalAngle: best?.bestAngle ?? null,
        gridAngle: input.options.gridAngle, warnings: validation.warnings,
        route: JSON.parse(P.exportToGeoJSON(input)),
      });
  }
}

export async function handle(request, planner, Parser, limiter) {
  try {
    const path = new URL(request.url).pathname;
    if (request.method === 'OPTIONS') return new Response(null, { status: 204, headers });
    if (path === '/openapi.json' && request.method === 'GET') return json(spec);
    const operation = Object.hasOwn(spec.paths, path) && spec.paths[path];
    check(operation, 'Unknown endpoint', 404, 'notFound');
    const method = operation.get ? 'GET' : 'POST';
    if (request.method !== method) return json({ code: 'method', message: 'Expected ' + method }, 405, { Allow: method + ', OPTIONS' });
    if (path === '/v1/health') return json({ ok: true, version: spec.info.version });
    if (path === '/v1/cameras') return json(planner.CAMERA_PRESETS);
    if (limiter) {
      const { success } = await limiter.limit({ key: request.headers.get('CF-Connecting-IP') || 'local' });
      if (!success) return json({ code: 'rateLimit', message: 'Try again in a minute' }, 429, { 'Retry-After': '60' });
    }
    return run(operation.post.operationId, await readInput(request, Parser), planner);
  } catch (e) {
    if (e instanceof ApiError) return json({ code: e.code, message: e.message }, e.status);
    console.error('Planner request failed', e.name);
    return json({ code: 'internal', message: 'Unable to process mission' }, 500);
  }
}
