# Ökmen Algorithm benchmarks

Reproducible experiments for the [Ökmen Algorithm](../ALGORITHM.md) on seeded synthetic fields. They need Node.js 18.14 or later and no extra packages.

```bash
npm run bench                          # quick run, results in benchmarks/results/quick
node benchmarks/run.mjs --full         # the run used for reported figures, results in benchmarks/results/full
```

Each run writes `summary.md` with the tables and `results.csv` with one row per field and method. The same options and seed reproduce every value in the CSV. Planning times appear only in the summary because they depend on the machine.

## Questions and methods

**1. Does ordering with routed distances help?** Every method below receives the same clipped segments and uses the same detour routing. Only the visiting order and the direction of each segment differ, so coverage is identical.

| Method | Description |
| --- | --- |
| `sweep` | Back-and-forth order, no optimization |
| `nearest` | Always fly to the nearest remaining segment end, measured by detour length |
| `two-opt-straight` | The same bounded 2-opt, but priced with straight-line distances |
| `okmen` | The planner's own implementation |
| `two-opt-unbounded` | 2-opt with detour lengths, without the pass and window limits |
| `okmen-free` | The planner's own implementation with `freeEndpoints` |

All except `okmen-free` keep the first and last segment of the back-and-forth order.

**2. How far is the result from the optimum?** On small fields with up to 14 segments, a Held-Karp dynamic program finds the shortest order and directions. `exact-fixed` keeps the same first and last segment. `exact-free` may start and end anywhere, which shows what that restriction costs and how good `okmen-free` is.

**3. What does the angle search add?** `edge-angle` aligns the grid with the longest survey edge. `search` is the full angle and entry-corner search with the 95% coverage guard. `search-no-guard` disables the guard.

**4. How does it compare with other planners?** Both comparisons use the same fields, need Docker and are not part of `npm run bench`.

- [`fields2cover/`](fields2cover/README.md) runs Fields2Cover 2.1.0.
- [`polygon_coverage/`](polygon_coverage/README.md) runs the planner of Bähnemann et al., which splits the area into cells.

## Fields

[`fields.mjs`](fields.mjs) cycles through rectangular, convex and concave (L and U) surveys and through the obstacle counts, so every combination gets the same number of samples.

| Parameter | Ordering and angle suites | Exact suite |
| --- | --- | --- |
| Width and height before rotation | 150 to 400 m | 80 to 200 m |
| Obstacles | 1, 2, 4 or 8 | 1, 2 or 3 |
| Line spacing | 8 to 20 m | 15 to 30 m |
| Clearance | 2 to 5 m | 2 to 5 m |
| Turnaround extension | 0, 5 or 10 m | 0, 5 or 10 m |

Obstacles are circles, convex polygons or long thin barriers in random directions. They may overlap each other or cross the survey boundary. Some fields are therefore cut into parts that no route can connect. These are left out of the averages, and the summary gives the number used.

## Measurements

[`checks.mjs`](checks.mjs) measures the finished waypoints without using the planner's geometry code or statistics.

- **Route length** runs from the first to the last waypoint. Flights to and from home are not included.
- **Connections** are the route without survey lines and turnaround extensions. This is the only part that ordering can change.
- **Clearance** is the exact smallest distance between any flight leg and any original obstacle.
- **Area covered** is the share of a sample grid, outside the buffered obstacles, that lies within half a line spacing of a survey line.
- **Turns** are heading changes of at least 20°.

A run fails with exit code 1 if a route breaks the clearance, if orderings differ in coverage, if the exact solver returns a longer route than the heuristic, or if a free start and end makes a route longer.

## Limits

- The fields are synthetic. Real parcels and obstacle maps may behave differently.
- `nearest` is a simple baseline, and only two external planners have been compared. Use `--export fields.json` to write the same fields in metres for comparison with other tools.
- Route length is not battery use. Wind, acceleration and turn time are not modelled.
