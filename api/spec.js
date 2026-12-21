const sample = {
  surveyPolygon: [[39.92, 32.85], [39.921, 32.85], [39.921, 32.852], [39.92, 32.852]],
  obstacles: [{ type: 'circle', center: [39.9205, 32.851], radius: 12 }],
  altitude: 50, spacing: 20,
};
const point = {
  description: 'WGS84 latitude and longitude in degrees',
  oneOf: [
    { type: 'array', minItems: 2, maxItems: 2, items: { type: 'number' }, description: '[latitude, longitude]' },
    { type: 'object', required: ['lat', 'lon'], properties: {
      lat: { type: 'number', minimum: -90, maximum: 90 }, lon: { type: 'number', minimum: -180, maximum: 180 },
    } },
  ],
};
const polygon = { type: 'array', minItems: 3, items: point };
const number = { type: 'number' };
const format = { type: 'string', enum: ['json', 'geojson', 'kml', 'kmz', 'plan'] };
const file = { type: 'string', format: 'binary' };
const operations = {
  plan: 'Plan a survey route and export a map or mission',
  optimize: 'Find the best angle and return the optimized route',
  convert: 'Replan the input geometry and export it (default GeoJSON)',
  coverage: 'Calculate photo coverage, footprints and cell counts',
  validate: 'Generate a plan and check its geometry and flight legs',
  battery: 'Split a plan into battery missions',
  corridor: 'Build a survey polygon along a centerline',
  cameras: 'List camera presets',
  health: 'Check API availability',
};
const paths = {};
for (const [id, summary] of Object.entries(operations)) {
  const get = ['health', 'cameras'].includes(id);
  const exports = ['plan', 'optimize', 'convert'].includes(id);
  const extra = {
    coverage: { camera: 'mavic3e', resolution: 64 },
    battery: { homePosition: sample.surveyPolygon[0], maxFlightTimeSec: 180, reservePercent: 20 },
    convert: { format: 'geojson' },
  }[id];
  const corridor = id === 'corridor';
  const example = corridor ? { points: sample.surveyPolygon.slice(0, 3), widthM: 40 } : { ...sample, ...extra };
  const schema = corridor ? {
    type: 'object', required: ['points', 'widthM'], properties: { points: { type: 'array', items: point, minItems: 2 }, widthM: number },
  } : {
    type: 'object', required: ['surveyPolygon'], properties: {
      surveyPolygon: polygon, obstacles: { type: 'array', items: { type: 'object',
        required: ['type'], properties: { type: { type: 'string', enum: ['circle', 'polygon'] }, center: point, radius: number, vertices: polygon } } },
      altitude: number, spacing: number, clearance: number, gridAngle: number, speed: number, triggerDistance: number,
      options: { type: 'object', description: 'Optional nested flight settings, including homePosition, routeApproach and routeReturn.' },
      optimize: { type: 'boolean' },
      ...(exports && { format, droneProfile: { type: 'string' } }),
      ...(id === 'coverage' && { camera: { type: 'string' }, resolution: number }),
      ...(id === 'battery' && { maxFlightTimeSec: number, reservePercent: number }),
    },
  };
  const content = { 'application/json': { schema, example } };
  if (!corridor) content['multipart/form-data'] = {
    schema: { type: 'object', required: ['file'], properties: {
      file: { ...file, description: 'KML, GeoJSON or JSON mission' }, altitude: number, spacing: number,
      ...(exports && { format }), optimize: { type: 'boolean' },
    } },
  };
  const responses = { 200: { description: summary, content: {
    'application/json': { schema: { type: 'object' } },
    ...(exports && {
      'application/geo+json': { schema: { type: 'object' } },
      'application/vnd.google-earth.kml+xml': { schema: file },
      'application/vnd.google-earth.kmz': { schema: file },
    }),
  } }, default: { description: 'Error with code and message. Invalid requests return 400, infeasible plans 422, rate limits 429.' } };
  paths['/v1/' + id] = { [get ? 'get' : 'post']: {
    operationId: id, summary, responses, ...(!get && { requestBody: { required: true, content } }),
  } };
}
export const spec = {
  openapi: '3.0.3',
  info: {
    title: 'Survey Obstacle API', version: '1.0.0',
    description: 'Use [latitude, longitude] in JSON missions and [longitude, latitude] in GeoJSON. Distances are metres. ' +
      'Choose application/json or multipart/form-data. The first unmarked KML polygon defines the survey. Holes and subsequent unmarked polygons are exclusions. ' +
      'Set format in the body to select a download. Review generated missions before flight. Maximum input 512 KiB and 256 vertices including obstacles.',
  },
  paths,
};
