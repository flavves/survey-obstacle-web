#!/usr/bin/env node
// Compares the Ökmen Algorithm with the planner of Bähnemann et al., which runs in a container (see README.md here).
// Usage: node benchmarks/polygon_coverage/compare.mjs [--search N] [--seed 1] [--workers N] [--out DIR]
import fs from 'node:fs';
import path from 'node:path';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';
import { isMainThread } from 'node:worker_threads';
import { pointInPolygon, polygonArea, toPlannerInput } from '../fields.mjs';
import { coveredShare, measurePath } from '../checks.mjs';
import { DEFAULT_WORKERS, runPool, serveTasks } from '../pool.mjs';
import { COLUMNS, comparisonField, groupById, prepare as prepareArea, report, runContainer } from '../fields2cover/compare.mjs';
import { summarizeComparison } from './summary.mjs';

const planner = createRequire(import.meta.url)('../../planner.js');
const IMAGE = 'okmen-bench-polygon-coverage:e4e977e';
const points = (ring) => ring.map(([x, y]) => ({ x, y }));

// A point well inside the free area. The planner needs a start and a goal, and both legs to it are free.
function insidePoint([outer, ...holes]) {
  const ring = points(outer);
  const middle = { x: ring.reduce((s, p) => s + p.x, 0) / ring.length, y: ring.reduce((s, p) => s + p.y, 0) / ring.length };
  for (let i = 1; i < 20000; ++i) {
    const [angle, radius] = [i * 2.399963, 0.9 * Math.sqrt(i)];
    const p = { x: middle.x + radius * Math.cos(angle), y: middle.y + radius * Math.sin(angle) };
    if (pointInPolygon(p, ring) && !holes.some((h) => pointInPolygon(p, points(h)))) return [p.x, p.y];
  }
  throw new Error('no point inside the area');
}

export function prepare(task) {
  const [area] = prepareArea({ ...task, suite: 'search' });
  if (!area) return [];
  // Clearance can cut off corners that are too small for a survey line. Plan the part that holds the lines.
  const [polygon] = area.polygons.sort((a, b) => polygonArea(points(b[0])) - polygonArea(points(a[0])));
  const { spacing } = comparisonField({ ...task, suite: 'search' });
  const common = { id: area.id, polygon, spacing, start: insidePoint(polygon), offset_polygons: false, single_direction: false };
  return [
    { ...common, method: 'gtsp-default', wall_distance: 0 },
    { ...common, method: 'gtsp-inset', wall_distance: spacing / 2 },
    { ...common, method: 'gtsp-offset', wall_distance: spacing / 2, offset_polygons: true },
  ];
}

// Local path of a plan, in the form that measurePath reads. The parts of a sweep that run along its line
// direction are survey lines. Everything else connects them.
export function sweepPath({ sweeps, directions, connections }) {
  const result = [];
  const add = ([x, y], type, transect) => result.push({ x, y, type, transect });
  sweeps.forEach((sweep, i) => {
    const [dx, dy] = directions[i];
    const norm = Math.hypot(dx, dy);
    for (let j = 1; j < sweep.length; ++j) {
      const [a, b] = [sweep[j - 1], sweep[j]];
      const across = Math.abs((b[0] - a[0]) * dy - (b[1] - a[1]) * dx) / norm;
      const isLine = across < 1e-3 && Math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-3;
      add(a, isLine ? 'surveyEntry' : 'interior', isLine ? `${i}:${j}` : -1);
      add(b, isLine ? 'surveyExit' : 'interior', isLine ? `${i}:${j}` : -1);
    }
    for (const p of connections[i] ?? []) add(p, 'interior', -1);
  });
  return result;
}

export function evaluate({ task, answers }) {
  const field = comparisonField({ ...task, suite: 'search' });
  const { proj, input } = toPlannerInput(field, planner);
  const rows = [];
  const add = (method, status, route, ms) => {
    const row = { suite: 'search', field: `search-${task.index}`, shape: field.shape, obstacles: field.obstacles.length, method, status, ms };
    if (route) {
      const m = measurePath(route, field);
      Object.assign(row, {
        segments: m.lines.length, total_m: m.total, connection_m: m.connection, coverage_m: m.coverage, turns: m.turns,
        clearance_margin_m: m.clearance - field.clearance, covered_share: coveredShare(m.lines, field),
        // A camera that also records on the connections sees more.
        route_covered_share: coveredShare(route.slice(1).map((p, i) => [route[i], p]), field),
      });
    }
    rows.push(row);
  };
  for (const [method, freeEndpoints] of [['okmen-search', false], ['okmen-search-free', true]]) {
    const started = performance.now();
    const { result } = planner.findOptimalSurveyPlan({ ...input, options: { ...input.options, freeEndpoints }, minCoverageRatio: 0.95 });
    const ms = performance.now() - started;
    const route = result.ok && result.waypoints.map((w) => ({ ...proj.toLocal(w.coord), type: w.coordType, transect: w.transectIndex }));
    add(method, result.ok ? 'ok' : result.errorCode, route, ms);
  }
  for (const answer of answers) {
    if (answer.error) add(answer.method, answer.error, null, answer.ms);
    else {
      const status = answer.sweeps.length === answer.cells ? 'ok' : `flew ${answer.sweeps.length} of ${answer.cells} cells`;
      add(answer.method, status, sweepPath(answer), answer.ms);
    }
  }
  return rows;
}

async function main() {
  const options = { search: 96, seed: 1, workers: Math.min(8, DEFAULT_WORKERS),
    out: path.join(path.dirname(fileURLToPath(import.meta.url)), '..', 'results', 'polygon_coverage') };
  const argv = process.argv.slice(2);
  for (let i = 0; i < argv.length; i += 2) {
    const key = argv[i].replace(/^--/, '');
    if (!(key in options) || argv[i + 1] === undefined) throw new Error(`Unknown or incomplete option: ${argv[i]}`);
    options[key] = key === 'out' ? argv[i + 1] : Number(argv[i + 1]);
    if (Number.isNaN(options[key])) throw new Error(`${argv[i]} needs a number`);
  }
  const clock = (label, from) => console.error(`${label}: ${((performance.now() - from) / 1000).toFixed(0)} s`);
  const tasks = Array.from({ length: options.search }, (_, index) => ({ index, seed: options.seed }));
  let from = performance.now();
  const prepared = (await runPool(import.meta.url, tasks.map((task) => ({ step: 'prepare', task })), options.workers)).flat();
  clock(`Prepared ${prepared.length} tasks`, from);
  from = performance.now();
  const answers = groupById(await runContainer(IMAGE, prepared, options.workers));
  clock('Bähnemann et al.', from);
  from = performance.now();
  const rows = (await runPool(import.meta.url,
    tasks.map((task) => ({ step: 'evaluate', task, answers: answers.get(`search-${task.index}`) ?? [] })), options.workers)).flat();
  clock('Evaluation', from);
  report({ rows, ...summarizeComparison({ rows, options }), out: options.out, columns: [...COLUMNS, 'route_covered_share'] });
}

serveTasks(import.meta.url, (message) => (message.step === 'prepare' ? prepare(message.task) : evaluate(message)));
if (isMainThread && process.argv[1] && fs.realpathSync(process.argv[1]) === fileURLToPath(import.meta.url)) await main();
