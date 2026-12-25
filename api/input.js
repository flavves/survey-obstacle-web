export class ApiError extends Error {
  constructor(message, status = 400, code = 'invalidInput') {
    super(message);
    this.status = status;
    this.code = code;
  }
}

export function check(ok, message, status, code) {
  if (!ok) throw new ApiError(message, status, code);
}

const MAX_BYTES = 512 * 1024;
const numericFields = {
  altitude: [2, 10000], spacing: [1, 10000], gridAngle: [-360, 360],
  speed: [0.5, 100], clearance: [0, 10000], triggerDistance: [1, 10000],
  boundaryInset: [0, 10000], turnaroundDistance: [0, 10000],
};
const flags = ['clipToBoundary', 'refly90Degrees', 'flyAlternateTransects', 'optimizeOrder', 'freeEndpoints',
  'routeApproach', 'routeReturn', 'hoverAndCapture'];
const options = [...Object.keys(numericFields), ...flags, 'homePosition', 'additionalPolygons', 'entryPoint'];
const fields = ['format', 'optimize', 'autoOptimize', 'droneProfile', 'resolution', 'camera',
  'maxFlightTimeSec', 'reservePercent', ...options];

export function number(n, min, max, name) {
  check(Number.isFinite(n) && n >= min && n <= max, name + ' must be between ' + min + ' and ' + max);
  return n;
}

function object(value, allowed, name) {
  check(value && typeof value === 'object' && !Array.isArray(value), 'Expected object for ' + name);
  for (const key of Object.keys(value)) check(allowed.includes(key), 'Unknown field in ' + name + ': ' + key.slice(0, 64));
}

function point(value) {
  if (Array.isArray(value)) check(value.length === 2, 'Use [latitude, longitude]');
  const [lat, lon] = Array.isArray(value) ? value : [value?.lat, value?.lon];
  return { lat: number(lat, -90, 90, 'lat'), lon: number(lon, -180, 180, 'lon') };
}

export function points(list, polygon = true) {
  check(Array.isArray(list) && list.length <= 257, 'Expected up to 256 vertices');
  const result = list.map(point);
  const end = result.at(-1);
  if (polygon && end && end.lat === result[0].lat && end.lon === result[0].lon) result.pop();
  check(result.length >= (polygon ? 3 : 2), 'Too few vertices');
  return result;
}

function parseKml(text, Parser) {
  check(!/<!DOCTYPE|<!ENTITY/i.test(text), 'DTD and entity declarations are unsupported');
  const doc = new Parser({ onError() { throw new ApiError('Malformed KML'); } }).parseFromString(text, 'application/xml');
  const nodes = (parent, tag) => Array.from(parent.getElementsByTagNameNS('*', tag));
  check(!nodes(doc, 'parsererror').length, 'Malformed KML');
  const areas = [], obstacles = [];
  for (const poly of nodes(doc, 'Polygon')) {
    let mark = poly.parentNode;
    while (mark && mark.localName !== 'Placemark') mark = mark.parentNode;
    const role = mark && nodes(mark, 'Data').find(d => d.getAttribute('name') === 'surveyPlannerRole')?.textContent.trim();
    if (role === 'preview') continue;
    const outer = nodes(poly, 'outerBoundaryIs');
    const holes = nodes(poly, 'innerBoundaryIs');
    check(outer.length === 1 && nodes(poly, 'coordinates').length === holes.length + 1, 'Invalid KML boundaries');
    for (const ring of [...outer, ...holes]) {
      const coords = nodes(ring, 'coordinates');
      check(coords.length === 1, 'Missing KML coordinates');
      const vertices = coords[0].textContent.trim().split(/\s+/).map(token => {
        const [lon, lat] = token.split(',');
        check(lon && lat, 'Invalid KML coordinate');
        return [Number(lat), Number(lon)];
      });
      if (ring === outer[0] && (role === 'survey' || (!areas.length && role !== 'obstacle'))) areas.push(vertices);
      else obstacles.push({ type: 'polygon', vertices });
    }
  }
  check(areas.length, 'KML needs a survey Polygon');
  return { surveyPolygon: areas[0], obstacles, additionalPolygons: areas.slice(1) };
}

function parseGeoJSON(data) {
  const features = data.type === 'FeatureCollection' ? data.features : [data];
  check(Array.isArray(features), 'Invalid GeoJSON features');
  const areas = [], obstacles = [];
  for (const feature of features) {
    const geometry = feature?.type === 'Feature' ? feature.geometry : feature;
    const role = feature?.properties?.role;
    if (role === 'waypoint' || role === 'flightPath') continue;
    check(geometry && ['Polygon', 'MultiPolygon'].includes(geometry.type), 'Expected GeoJSON Polygon or MultiPolygon');
    const polygons = geometry.type === 'Polygon' ? [geometry.coordinates] : geometry.coordinates;
    check(Array.isArray(polygons) && polygons.length, 'Missing GeoJSON polygons');
    for (const polygon of polygons) {
      check(Array.isArray(polygon) && polygon.length, 'Missing GeoJSON rings');
      polygon.forEach((ring, i) => {
        check(Array.isArray(ring), 'Invalid GeoJSON ring');
        const vertices = ring.map(p => {
          check(Array.isArray(p), 'Expected [longitude, latitude]');
          return [p[1], p[0]];
        });
        if (i === 0 && role !== 'obstacle') areas.push(vertices);
        else obstacles.push({ type: 'polygon', vertices });
      });
    }
  }
  check(areas.length, 'Missing survey polygon');
  return { surveyPolygon: areas[0], obstacles, additionalPolygons: areas.slice(1) };
}

function jsonInput(text) {
  const value = JSON.parse(text);
  return value?.type ? parseGeoJSON(value) : value;
}

export async function readInput(request, Parser) {
  const type = request.headers.get('content-type') || '';
  const media = type.split(';')[0].trim().toLowerCase();
  const sizeCheck = size => check(size <= MAX_BYTES, 'Maximum body size is 512 KiB', 413, 'tooLarge');
  sizeCheck(Number(request.headers.get('content-length')));
  check(request.body, 'Request body required');
  const reader = request.body.getReader();
  const chunks = [];
  let size = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    size += value.byteLength;
    sizeCheck(size);
    chunks.push(value);
  }
  const body = new Response(new Blob(chunks), { headers: { 'Content-Type': type } });
  try {
    if (media === 'application/json' || media === 'application/geo+json') return jsonInput(await body.text());
    if (media === 'application/vnd.google-earth.kml+xml') return parseKml(await body.text(), Parser);
    check(media === 'multipart/form-data', 'Expected JSON, GeoJSON, KML or multipart/form-data', 415, 'unsupportedMedia');
    const form = await body.formData();
    const file = form.get('file');
    check(file && typeof file.text === 'function' && form.getAll('file').length === 1, 'Upload one file');
    const text = await file.text();
    const value = text.trimStart().startsWith('<') ? parseKml(text, Parser) : jsonInput(text);
    for (const [key, field] of form) {
      if (key === 'file') continue;
      check(fields.includes(key) && typeof field === 'string', 'Invalid form field');
      if (!field.length) continue;
      value[key] = ['format', 'droneProfile', 'camera'].includes(key) ? field : JSON.parse(field);
    }
    return value;
  } catch (e) {
    if (e instanceof ApiError) throw e;
    throw new ApiError('Malformed request or file');
  }
}

export function mission(data, planner) {
  object(data, ['surveyPolygon', 'obstacles', 'options', ...fields], 'request');
  const surveyPolygon = points(data.surveyPolygon);
  const opts = data.options === undefined ? {} : data.options;
  object(opts, options, 'options');
  const normalized = { altitude: 30, spacing: 20, speed: 5, triggerDistance: 15, gridAngle: 0,
    clearance: planner.DEFAULT_OBSTACLE_CLEARANCE, ...opts };
  for (const key of options) {
    if (Object.hasOwn(data, key)) {
      check(!Object.hasOwn(opts, key), 'Duplicate option: ' + key);
      normalized[key] = data[key];
    }
  }
  for (const [key, [min, max]] of Object.entries(numericFields)) {
    if (normalized[key] !== undefined) number(normalized[key], min, max, key);
  }
  for (const key of flags) check(normalized[key] === undefined || typeof normalized[key] === 'boolean', 'Invalid ' + key);
  if (normalized.entryPoint !== undefined) check([0,1,2,3].includes(normalized.entryPoint), 'Invalid entryPoint');
  if (normalized.homePosition != null) normalized.homePosition = point(normalized.homePosition);
  check(!((normalized.routeApproach || normalized.routeReturn) && !normalized.homePosition), 'Home position required');
  const extra = normalized.additionalPolygons === undefined ? [] : normalized.additionalPolygons;
  check(Array.isArray(extra) && extra.length <= 8, 'Expected up to 8 additional areas');
  normalized.additionalPolygons = extra.map(ring => points(ring));
  const obs = data.obstacles === undefined ? [] : data.obstacles;
  check(Array.isArray(obs) && obs.length <= 32, 'Expected up to 32 obstacles');
  const obstacles = obs.map(o => {
    check(o && ['polygon', 'circle'].includes(o.type), 'Invalid obstacle');
    check(o.inclusion === undefined || o.inclusion === false, 'Only exclusion obstacles are supported');
    const base = { type: o.type };
    if (o.name !== undefined) {
      check(typeof o.name === 'string' && o.name.length <= 128, 'Invalid obstacle name');
      base.name = o.name;
    }
    return o.type === 'polygon' ? { ...base, vertices: points(o.vertices) }
      : { ...base, center: point(o.center), radius: number(o.radius, 0.1, 10000, 'radius') };
  });
  const vertices = surveyPolygon.concat(...normalized.additionalPolygons);
  const complexity = obstacles.reduce((n, o) => n + (o.vertices?.length ?? 8), vertices.length);
  check(complexity <= 256, 'Maximum 256 vertices including obstacles', 422, 'tooComplex');
  const span = Math.max(...vertices.map(p => planner.geoDistance(surveyPolygon[0], p)));
  const lines = span * (normalized.refly90Degrees ? 2 : 1) / normalized.spacing;
  check(span <= 50000 && lines <= 500 && (!normalized.hoverAndCapture || lines * span / normalized.triggerDistance < 5000),
    'Reduce area size or increase spacing', 422, 'tooComplex');
  return { surveyPolygon, obstacles, options: normalized };
}
