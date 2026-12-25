#!/usr/bin/env node
// Writes cases.txt: fields with the route length that planner.js gives. Every language version is tested against it.
// Usage: node tests/parity/build.mjs   (run it again after an intended change of the routes)
import fs from 'node:fs';
import { createRequire } from 'node:module';
import { makeField, makeRng, toPlannerInput } from '../../benchmarks/fields.mjs';

const planner = createRequire(import.meta.url)('../../planner.js');
// Before version 0.9.0 the C++, Rust and C# versions flew through an obstacle on fields 5 and 19, kept too little
// clearance on 29 and found no route on 33.
const FIELDS = [1, 5, 19, 22, 29, 33];
const MODES = ['default', 'free', 'free-home', 'free-pinned'];

const lines = ['# mode spacing clearance turnaround angle home_lat home_lon route_m vertices (lat lon)... obstacles (C lat lon radius | P vertices (lat lon)...)...',
  '# route_m is 0 when no safe route exists. Written by build.mjs.'];
for (const index of FIELDS) {
  const { proj, input } = toPlannerInput(makeField('ordering', index, 3), planner);
  const rng = makeRng(index + 5);
  const [angle, distance] = [2 * Math.PI * rng(), 150 + 200 * rng()];
  const home = proj.toGeo({ x: distance * Math.cos(angle), y: distance * Math.sin(angle) });
  const pairs = (points) => points.flatMap((p) => [p.lat, p.lon]);
  for (const mode of MODES) {
    const options = {
      ...input.options, freeEndpoints: mode !== 'default',
      ...(mode === 'free-home' && { homePosition: home, routeApproach: true, routeReturn: true }),
      ...(mode === 'free-pinned' && { startVertexIndex: 0 }),
    };
    const result = planner.planSurvey({ ...input, options });
    lines.push([mode, options.spacing, options.clearance, options.turnaroundDistance, options.gridAngle, home.lat, home.lon,
      result.ok ? result.stats.totalDistance.toFixed(3) : 0, input.surveyPolygon.length, ...pairs(input.surveyPolygon), input.obstacles.length,
      ...input.obstacles.flatMap((o) => (o.type === 'circle' ? ['C', o.center.lat, o.center.lon, o.radius] : ['P', o.vertices.length, ...pairs(o.vertices)])),
    ].join(' '));
  }
}
fs.writeFileSync(new URL('cases.txt', import.meta.url), lines.join('\n') + '\n');
