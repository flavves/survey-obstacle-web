#!/usr/bin/env node
// Usage: node benchmarks/run.mjs [--full] [--ordering N] [--exact N] [--angle N] [--seed 1]
//                                [--workers N] [--out DIR] [--export fields.json]
import fs from 'node:fs';
import os from 'node:os';
import path from 'node:path';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';
import { isMainThread, parentPort, Worker } from 'node:worker_threads';
import { makeField, toPlannerInput } from './fields.mjs';
import { EXACT_LIMIT, planWithOrdering } from './ordering.mjs';
import { coveredShare, measure } from './checks.mjs';
import { summarize } from './summary.mjs';

const planner = createRequire(import.meta.url)('../planner.js');

export const METHODS = {
  ordering: ['sweep', 'nearest', 'two-opt-straight', 'okmen', 'two-opt-unbounded'],
  exact: ['sweep', 'nearest', 'two-opt-straight', 'okmen', 'exact-fixed', 'exact-free'],
  angle: ['edge-angle', 'search', 'search-no-guard'],
};

function planAngle(input, method) {
  if (method === 'edge-angle') return planner.planSurvey(input);
  return planner.findOptimalSurveyPlan({ ...input, minCoverageRatio: method === 'search' ? 0.95 : 0 }).result;
}

export function runTask({ suite, index, seed, methods }) {
  const field = makeField(suite, index, seed);
  const { proj, input } = toPlannerInput(field, planner);
  const rows = [];
  let segments = null;
  for (const method of methods) {
    if (method.startsWith('exact') && segments > EXACT_LIMIT) continue;
    const started = performance.now();
    const result = suite === 'angle' ? planAngle(input, method) : planWithOrdering(planner, input, method);
    const ms = performance.now() - started;
    const row = {
      suite, field: field.id, shape: field.shape, obstacles: field.obstacles.length, method,
      status: result.ok ? 'ok' : result.errorCode,
    };
    rows.push(row);
    if (!result.ok) continue;
    segments = result.transects.length;
    const m = measure(result, field, proj);
    Object.assign(row, {
      segments,
      total_m: m.total,
      connection_m: m.connection,
      coverage_m: m.coverage,
      covered_share: suite === 'angle' ? coveredShare(m.lines, field) : undefined,
      turns: m.turns,
      clearance_margin_m: m.clearance - field.clearance,
      ms,
    });
  }
  return rows;
}

const QUICK = { ordering: 240, exact: 180, angle: 24 };
const FULL = { ordering: 1200, exact: 900, angle: 96 };

function parseArgs(args) {
  const argv = args.filter((a) => a !== '--full');
  const options = {
    ...(argv.length < args.length ? FULL : QUICK), seed: 1,
    workers: Math.max(1, Math.min(12, Math.floor(os.availableParallelism() * 0.6))),
    out: path.join(path.dirname(fileURLToPath(import.meta.url)), 'results', argv.length < args.length ? 'full' : 'quick'),
    export: '',
  };
  for (let i = 0; i < argv.length; i += 2) {
    const key = argv[i].replace(/^--/, '');
    if (!(key in options) || argv[i + 1] === undefined) throw new Error(`Unknown or incomplete option: ${argv[i]}`);
    options[key] = typeof options[key] === 'number' ? Number(argv[i + 1]) : argv[i + 1];
    if (Number.isNaN(options[key])) throw new Error(`${argv[i]} needs a number`);
  }
  return options;
}

function runPool(tasks, workers) {
  return new Promise((resolve, reject) => {
    const results = new Array(tasks.length);
    let next = 0;
    let done = 0;
    if (!tasks.length) resolve([]);
    for (let w = 0; w < Math.min(workers, tasks.length); ++w) {
      const worker = new Worker(fileURLToPath(import.meta.url));
      const feed = () => {
        if (next < tasks.length) worker.postMessage({ id: next, task: tasks[next++] });
        else worker.terminate();
      };
      worker.on('message', ({ id, rows }) => {
        results[id] = rows;
        if (++done === tasks.length) resolve(results);
        feed();
      });
      worker.on('error', reject);
      feed();
    }
  });
}

// Timed one at a time on the main thread, so parallel load does not distort the figures.
function timePlanning(seed) {
  const methods = ['sweep', 'nearest', 'okmen'];
  for (let i = 0; i < 24; ++i) runTask({ suite: 'ordering', index: i, seed: seed + 1000, methods });
  return Array.from({ length: 120 }, (_, i) => runTask({ suite: 'ordering', index: i, seed, methods })).flat();
}

const COLUMNS = ['suite', 'field', 'shape', 'obstacles', 'segments', 'method', 'status', 'total_m', 'connection_m',
  'coverage_m', 'covered_share', 'turns', 'clearance_margin_m'];

const cell = (value) => (value === undefined ? '' : typeof value === 'number' && !Number.isInteger(value) ? value.toFixed(4) : value);

async function main() {
  const options = parseArgs(process.argv.slice(2));
  const { seed } = options;
  if (options.export) {
    const fields = ['ordering', 'exact', 'angle'].flatMap((suite) =>
      Array.from({ length: options[suite] }, (_, i) => makeField(suite, i, seed)));
    fs.writeFileSync(options.export, JSON.stringify({ units: 'metres, x east, y north', seed, fields }));
    console.log(`${fields.length} fields written to ${options.export}`);
    return;
  }
  const started = performance.now();
  const tasks = [];
  // Angle searches dominate the run time: split them by method and start with the most obstacles.
  for (let i = 0; i < options.angle; ++i) {
    for (const method of METHODS.angle) tasks.push({ suite: 'angle', index: i, seed, methods: [method] });
  }
  const weight = (t) => (t.methods[0] === 'edge-angle' ? 0 : makeField('angle', t.index, seed).obstacles.length);
  tasks.sort((a, b) => weight(b) - weight(a) || a.index - b.index);
  for (const suite of ['ordering', 'exact']) {
    for (let i = 0; i < options[suite]; ++i) tasks.push({ suite, index: i, seed, methods: METHODS[suite] });
  }
  const rows = (await runPool(tasks, options.workers)).flat();
  const order = (r) => Object.keys(METHODS).indexOf(r.suite) * 1e7 + Number(r.field.split('-')[1]) * 10 + METHODS[r.suite].indexOf(r.method);
  rows.sort((a, b) => order(a) - order(b));

  const { markdown, problems } = summarize({ rows, timing: timePlanning(seed), options, exactLimit: EXACT_LIMIT });
  fs.mkdirSync(options.out, { recursive: true });
  fs.writeFileSync(path.join(options.out, 'results.csv'), [COLUMNS.join(','), ...rows.map((r) => COLUMNS.map((c) => cell(r[c])).join(','))].join('\n') + '\n');
  fs.writeFileSync(path.join(options.out, 'summary.md'), markdown);
  console.log(markdown);
  console.log(`Finished in ${((performance.now() - started) / 1000).toFixed(0)} s with ${options.workers} workers.`);
  if (problems.length) {
    console.error(`${problems.length} failed checks:\n${problems.slice(0, 20).join('\n')}`);
    process.exitCode = 1;
  }
}

if (!isMainThread) {
  parentPort.on('message', ({ id, task }) => parentPort.postMessage({ id, rows: runTask(task) }));
} else if (process.argv[1] && fs.realpathSync(process.argv[1]) === fileURLToPath(import.meta.url)) {
  await main();
}
