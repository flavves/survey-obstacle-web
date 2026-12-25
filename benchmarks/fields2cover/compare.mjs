#!/usr/bin/env node
// Compares the Ökmen Algorithm with Fields2Cover 2.1.0, which runs in a container (see README.md here).
// Usage: node benchmarks/fields2cover/compare.mjs [--ordering N] [--exact N] [--plan N] [--search N] [--seed 1]
//                                                 [--workers N] [--out DIR]
import fs from 'node:fs';
import path from 'node:path';
import { spawn } from 'node:child_process';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';
import { isMainThread } from 'node:worker_threads';
import { makeField, pointInPolygon, polygonArea, toPlannerInput } from '../fields.mjs';
import { EXACT_LIMIT, planWithOrdering } from '../ordering.mjs';
import { coveredShare, measure, measurePath } from '../checks.mjs';
import { DEFAULT_WORKERS, runPool, serveTasks } from '../pool.mjs';
import { summarizeComparison } from './summary.mjs';

const planner = createRequire(import.meta.url)('../../planner.js');
const IMAGE = 'okmen-bench-fields2cover:2.1.0';
const sweep = (count) => Array.from({ length: count }, (_, i) => 2 * i);
const signedArea = (ring) => ring.reduce((sum, a, i) => {
  const b = ring[(i + 1) % ring.length];
  return sum + (a.x * b.y - b.x * a.y) / 2;
}, 0);

// Groups the rings of an area into [outer, ...holes] polygons of [x, y] points.
export function toPolygons(rings) {
  const outers = rings.filter((r) => signedArea(r) > 0).sort((a, b) => polygonArea(a) - polygonArea(b));
  const polygons = outers.map((r) => [r]);
  for (const hole of rings.filter((r) => signedArea(r) < 0)) {
    // Holes may touch the outer ring at a vertex, so test the middle of an edge.
    const middle = { x: (hole[0].x + hole[1].x) / 2, y: (hole[0].y + hole[1].y) / 2 };
    const owner = polygons.find(([outer]) => pointInPolygon(middle, outer));
    if (owner) owner.push(hole);
  }
  return polygons.map((polygon) => polygon.map((r) => r.map((p) => [p.x, p.y])));
}

// The planning suites use the same fields as the main benchmark but without turnaround extensions,
// which Fields2Cover does not have.
const SOURCE = { ordering: 'ordering', exact: 'exact', plan: 'ordering', search: 'angle' };
export function comparisonField({ suite, index, seed }) {
  const field = makeField(SOURCE[suite], index, seed);
  return suite === 'plan' || suite === 'search' ? { ...field, turnaround: 0 } : field;
}

// Everything Fields2Cover needs to know about one field, as tasks for plan.py.
export function prepare(task) {
  const field = comparisonField(task);
  const { proj, input } = toPlannerInput(field, planner);
  // The planner works in metres from the first survey vertex. Move everything to the frame of the field.
  const own = planner.makeLocalProjection(input.surveyPolygon[0]);
  const shift = (p) => proj.toLocal(own.toGeo(p));
  const id = `${task.suite}-${task.index}`;
  const common = { id, width: field.spacing, seconds: 1 };
  let captured = null;
  const result = planWithOrdering(planner, input, (count, costs, segments, routing) => {
    captured = { costs, segments, polygons: toPolygons(routing._area.rings().map((ring) => ring.map(shift))) };
    return sweep(count);
  });
  if (!result.ok || !captured) return [];
  const { polygons, segments, costs } = captured;
  if (task.suite === 'plan' || task.suite === 'search') {
    // Fields2Cover measures angles counter-clockwise from east, in radians.
    const angle = ((90 - field.gridAngle) * Math.PI) / 180;
    const plan = { ...common, mode: 'plan', polygons, angle, guided: true };
    return task.suite === 'plan'
      ? [{ ...plan, method: 'f2c-plan', decompose: false, best_angle: false },
         { ...plan, method: 'f2c-plan-cells', decompose: true, best_angle: false }]
      : [{ ...plan, method: 'f2c-best-angle', decompose: false, best_angle: true },
         { ...plan, method: 'f2c-cells-best-angle', decompose: true, best_angle: true }];
  }
  const ends = segments.flatMap((s) => [s.flight.p1, s.flight.p2]);
  const swaths = segments.map(({ flight }) => [flight.p1, flight.p2].map(shift).flatMap((p) => [p.x, p.y]));
  const matrix = ends.map((_, a) => Array.from({ length: a }, (__, b) => (a >> 1 === b >> 1 ? 0 : costs.routed(a, b))));
  const order = { ...common, mode: 'order', polygons, swaths };
  const solver = { ...common, mode: 'solver', costs: matrix, guided: true };
  return [
    { ...order, method: 'f2c-order', guided: false },
    { ...order, method: 'f2c-order-guided', guided: true },
    { ...solver, method: 'f2c-solver-free', fixed_ends: false },
    { ...solver, method: 'f2c-solver-fixed', fixed_ends: true },
  ];
}

// Local path of a complete Fields2Cover plan, in the form that measurePath reads.
export function nativePath({ connections, swaths }) {
  const at = ([x, y], type, transect) => ({ x, y, type, transect });
  return Array.from({ length: Math.max(connections.length, swaths.length) }, (_, i) => [
    ...(connections[i] ?? []).map((p) => at(p, 'interior', -1)),
    ...(swaths[i] ?? []).flatMap(([a, b], j) => [at(a, 'surveyEntry', `${i}:${j}`), at(b, 'surveyExit', `${i}:${j}`)]),
  ]).flat();
}

// Fields2Cover leaves a connection empty when it finds no way between two swaths. That is a missing
// connection, not a flight path, so such a plan must not be measured as if it flew straight there.
export function missingConnections({ connections, swaths }) {
  let missing = 0;
  for (let i = 1; i < swaths.length; ++i) {
    const from = swaths[i - 1].at(-1)[1];
    const to = swaths[i][0][0];
    if (!connections[i]?.length && Math.hypot(from[0] - to[0], from[1] - to[1]) > 1e-3) ++missing;
  }
  return missing;
}

const OWN = {
  ordering: ['sweep', 'okmen'], exact: ['okmen', 'exact-fixed', 'exact-free'], plan: ['okmen'], search: ['okmen', 'okmen-search'],
};

export function evaluate({ task, answers }) {
  const field = comparisonField(task);
  const { proj, input } = toPlannerInput(field, planner);
  const whole = task.suite === 'plan' || task.suite === 'search';
  const rows = [];
  const add = (method, status, m, extra = {}) => rows.push({
    suite: task.suite, field: `${task.suite}-${task.index}`, shape: field.shape, obstacles: field.obstacles.length, method, status,
    ...(m && {
      segments: m.lines.length, total_m: m.total, connection_m: m.connection, coverage_m: m.coverage,
      covered_share: whole ? coveredShare(m.lines, field) : undefined, turns: m.turns, clearance_margin_m: m.clearance - field.clearance,
    }), ...extra,
  });
  const addPlan = (method, result) => add(method, result.ok ? 'ok' : result.errorCode, result.ok && measure(result, field, proj));
  let count = 0;
  for (const method of OWN[task.suite]) {
    if (method.startsWith('exact') && count > EXACT_LIMIT) continue;
    const result = method === 'okmen-search'
      ? planner.findOptimalSurveyPlan({ ...input, minCoverageRatio: 0.95 }).result
      : planWithOrdering(planner, input, method);
    count = result.transects?.length ?? 0;
    addPlan(method, result);
  }
  for (const answer of answers) {
    const extra = { ms: answer.ms };
    if (answer.error) add(answer.method, answer.error, null, extra);
    else if (whole) {
      const m = measurePath(nativePath(answer), field);
      // Counted here because the measurement skips lines shorter than 1 mm, which a split into cells can leave.
      const flown = answer.swaths.flat().length;
      const missing = missingConnections(answer);
      let status = 'ok';
      // At rare angles the split into cells drops a hole, and the lines then cross that obstacle.
      if (Math.abs(answer.area_change ?? 0) > 1) status = `split changed the area by ${answer.area_change.toFixed(0)} m2`;
      else if (!answer.generated || flown !== answer.generated) status = `flew ${flown} of ${answer.generated} swaths`;
      else if (missing) status = `${missing} connections missing`;
      add(answer.method, status, m, { ...extra, reported_m: answer.length });
    } else {
      try {
        let { order } = answer;
        // A route with fixed ends may come back in the opposite direction, which has the same length.
        if (answer.method === 'f2c-solver-fixed' && order[0] !== 0) order = order.map((id) => id ^ 1).reverse();
        addPlan(answer.method, planWithOrdering(planner, input, () => order));
      } catch (error) {
        add(answer.method, error.message, null, extra);
      }
    }
  }
  return rows;
}

// Sends every task to a container as JSON and reads one JSON answer per line.
export function runContainer(image, tasks, workers) {
  return new Promise((resolve, reject) => {
    const child = spawn('docker', ['run', '--rm', '-i', '--network', 'none', '-e', `WORKERS=${workers}`, image], { stdio: ['pipe', 'pipe', 'inherit'] });
    let text = '';
    child.stdout.on('data', (chunk) => { text += chunk; });
    child.on('error', reject);
    child.on('close', (code) => {
      if (code !== 0) reject(new Error(`${image} ended with code ${code}`));
      else resolve(text.split('\n').filter((line) => line.startsWith('{')).map((line) => JSON.parse(line)));
    });
    child.stdin.on('error', () => {});
    child.stdin.end(JSON.stringify(tasks));
  });
}

export const COLUMNS = ['suite', 'field', 'shape', 'obstacles', 'segments', 'method', 'status', 'total_m', 'connection_m',
  'coverage_m', 'covered_share', 'turns', 'clearance_margin_m'];
const cell = (v) => (v === undefined ? '' : typeof v === 'number' && !Number.isInteger(v) ? v.toFixed(4) : String(v).replaceAll(',', ';'));

export function groupById(items) {
  const groups = new Map();
  for (const item of items) groups.set(item.id, [...(groups.get(item.id) ?? []), item]);
  return groups;
}

export function report({ rows, markdown, problems, out, columns = COLUMNS }) {
  fs.mkdirSync(out, { recursive: true });
  fs.writeFileSync(path.join(out, 'results.csv'), [columns.join(','), ...rows.map((r) => columns.map((c) => cell(r[c])).join(','))].join('\n') + '\n');
  fs.writeFileSync(path.join(out, 'summary.md'), markdown);
  console.log(markdown);
  if (problems.length) {
    console.error(`${problems.length} failed checks:\n${problems.slice(0, 20).join('\n')}`);
    process.exitCode = 1;
  }
}

async function main() {
  const options = { ordering: 600, exact: 300, plan: 600, search: 96, seed: 1, workers: DEFAULT_WORKERS,
    out: path.join(path.dirname(fileURLToPath(import.meta.url)), '..', 'results', 'fields2cover') };
  const argv = process.argv.slice(2);
  for (let i = 0; i < argv.length; i += 2) {
    const key = argv[i].replace(/^--/, '');
    if (!(key in options) || argv[i + 1] === undefined) throw new Error(`Unknown or incomplete option: ${argv[i]}`);
    options[key] = key === 'out' ? argv[i + 1] : Number(argv[i + 1]);
    if (Number.isNaN(options[key])) throw new Error(`${argv[i]} needs a number`);
  }
  const clock = (label, from) => console.error(`${label}: ${((performance.now() - from) / 1000).toFixed(0)} s`);
  const tasks = ['search', 'ordering', 'plan', 'exact'].flatMap((suite) =>
    Array.from({ length: options[suite] }, (_, index) => ({ suite, index, seed: options.seed })));
  let from = performance.now();
  const prepared = (await runPool(import.meta.url, tasks.map((task) => ({ step: 'prepare', task })), options.workers)).flat();
  clock(`Prepared ${prepared.length} Fields2Cover tasks`, from);
  from = performance.now();
  const answers = groupById(await runContainer(IMAGE, prepared, options.workers));
  clock('Fields2Cover', from);
  from = performance.now();
  const expected = groupById(prepared);
  const rows = (await runPool(import.meta.url, tasks.map((task) => {
    const id = `${task.suite}-${task.index}`;
    const got = answers.get(id) ?? [];
    // A crash in the native library leaves no answer. Record it instead of dropping the field.
    const all = (expected.get(id) ?? []).map(({ method }) => got.find((a) => a.method === method) ?? { method, error: 'no answer' });
    return { step: 'evaluate', task, answers: all };
  }), options.workers)).flat();
  clock('Evaluation', from);

  const { markdown, problems } = summarizeComparison({ rows, options });
  report({ rows, markdown, problems, out: options.out });
}

serveTasks(import.meta.url, (message) => (message.step === 'prepare' ? prepare(message.task) : evaluate(message)));
if (isMainThread && process.argv[1] && fs.realpathSync(process.argv[1]) === fileURLToPath(import.meta.url)) await main();
