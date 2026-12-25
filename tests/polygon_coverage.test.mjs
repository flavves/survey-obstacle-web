// The comparison with the planner of Bähnemann et al. without its container: tasks, evaluation and summary.
import assert from 'node:assert/strict';
import test from 'node:test';
import { measurePath } from '../benchmarks/checks.mjs';
import { pointInPolygon } from '../benchmarks/fields.mjs';
import { evaluate, prepare, sweepPath } from '../benchmarks/polygon_coverage/compare.mjs';
import { summarizeComparison } from '../benchmarks/polygon_coverage/summary.mjs';

const points = (ring) => ring.map(([x, y]) => ({ x, y }));

test('tasks give the free area, its holes and a start point inside', () => {
  const tasks = prepare({ index: 1, seed: 1 });
  assert.deepEqual(tasks.map((t) => [t.method, t.wall_distance / t.spacing, t.offset_polygons]),
    [['gtsp-default', 0, false], ['gtsp-inset', 0.5, false], ['gtsp-offset', 0.5, true]]);
  const [{ polygon: [outer, ...holes], start: [x, y] }] = tasks;
  assert.ok(pointInPolygon({ x, y }, points(outer)));
  assert.ok(!holes.some((hole) => pointInPolygon({ x, y }, points(hole))));
});

test('only the parts along the sweep direction count as survey lines', () => {
  const answer = {
    sweeps: [[[0, 0], [10, 0], [10, 5], [0, 5]], [[0, 20], [0, 30]]],
    directions: [[-2, 0], [0, 1]],
    connections: [[[0, 5], [-3, 12], [0, 20]]],
  };
  const m = measurePath(sweepPath(answer), { obstacles: [{ type: 'circle', center: { x: 5, y: 2.5 }, radius: 1 }] });
  assert.deepEqual([m.lines.length, m.coverage, m.clearance], [3, 30, 1.5]);
  assert.ok(Math.abs(m.connection - 5 - Math.hypot(3, 7) - Math.hypot(3, 8)) < 1e-9);
  assert.ok(Math.abs(m.total - m.coverage - m.connection) < 1e-9);
});

test('incomplete answers and fields that were not tried are kept out of the averages', () => {
  const plan = { sweeps: [[[0, 0], [1, 0]]], directions: [[1, 0]], connections: [], cells: 1, ms: 5 };
  const answers = [{ method: 'gtsp-default', ...plan }, { method: 'gtsp-inset', ...plan, cells: 2 }, { method: 'gtsp-offset', error: 'no sweep plan graph', ms: 1 }];
  const rows = evaluate({ task: { index: 0, seed: 1 }, answers });
  assert.deepEqual(rows.map((r) => [r.method, r.status]), [['okmen-search', 'ok'], ['okmen-search-free', 'ok'],
    ['gtsp-default', 'ok'], ['gtsp-inset', 'flew 1 of 2 cells'], ['gtsp-offset', 'no sweep plan graph']]);
  const all = (field) => [...rows.slice(0, 3), { ...rows[2], method: 'gtsp-inset' }, { ...rows[2], method: 'gtsp-offset' }].map((r) => ({ ...r, field }));
  const untried = rows.slice(0, 2).map((r) => ({ ...r, field: 'untried' }));
  const { markdown } = summarizeComparison({ rows: [...rows, ...all('complete'), ...untried], options: { search: 3, seed: 1, workers: 1 } });
  assert.match(markdown, /1 fields where every method returned a complete plan, of 2 that were given to both planners/);
  assert.match(markdown, /\| search-0 \| .* \| no sweep plan graph \|/);
});
