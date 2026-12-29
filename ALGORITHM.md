# Ökmen Algorithm

*Full name: Ökmen Survey Planning Algorithm. Turkish: Ökmen Algoritması (Ökmen Tarama Planlama Algoritması).*

The **Ökmen Algorithm** is an obstacle-aware coverage path planning algorithm for UAV surveys, developed by **Batuhan Ökmen**. Given a survey polygon, a set of exclusion obstacles and a transect spacing, it produces one connected route that flies the survey lines outside every buffered obstacle, joins the pieces with shortest collision-free detours, and selects a grid angle that keeps the total flight distance low without giving up coverage.

This document defines what the name refers to. The packages keep the name `survey-obstacle-planner`; the Ökmen Algorithm is the planning engine inside them. In papers and documentation, give the full name on first use and the short name after that.

## Origin and scope

Batuhan Ökmen wrote the obstacle-aware planner in C++ in October 2026 and proposed it to QGroundControl in [mavlink/qgroundcontrol#15301](https://github.com/mavlink/qgroundcontrol/pull/15301). This repository ports it to JavaScript, Python, C++20, Rust and C#, and adds the grid-angle search and boundary offsets.

| Part | Origin |
| --- | --- |
| Buffered free-space model, transect clipping, detour routing, order optimization, coverage-guarded angle search, and how they are combined | Ökmen Algorithm |
| Base survey grid: parallel line generation, entry corner, alternate transects, 90° refly | Ported from QGroundControl's `SurveyComplexItem` |
| Visibility graphs, Dijkstra's algorithm, 2-opt, polygon clipping | Established methods, cited under [References](#references) |

Camera footprint calculation, battery splitting, simulation and file export belong to Survey Obstacle Planner and are not part of the Ökmen Algorithm.

## Problem

Work in a local east/north plane in metres, projected from WGS84.

| Symbol | Meaning |
| --- | --- |
| $P$ | Survey polygon after any boundary offsets |
| $O_1, \dots, O_m$ | Polygon or circular exclusion obstacles |
| $c \ge 0$ | Obstacle clearance |
| $s > 0$ | Transect spacing |
| $\tau \ge 0$ | Turnaround extension |
| $\theta$ | Grid angle, clockwise from north |
| $\varepsilon = 0.1$ m | Routing tolerance |

**Obstacle region.** A polygon obstacle is offset outward by $c + \varepsilon$ with miter joins. A circle with centre $q$ and radius $r$ becomes a regular octagon aligned with the grid, with circumradius

$$R = \frac{r + c + \varepsilon}{\cos(\pi/8)}$$

so that every octagon edge stays at least $c + \varepsilon$ outside the circle. The buffered shapes $B_c(O_i)$ are merged:

$$K = \bigcup_i B_c(O_i)$$

**Coverage and flight space.** Camera lines must lie in $C$. Connections and turnarounds must lie in $F$:

$$C = P \setminus K, \qquad F = (P \oplus \tau) \setminus K$$

where $P \oplus \tau$ is $P$ expanded by the turnaround distance.

**Segments.** Clipping each grid line at angle $\theta$ against $C$ gives coverage segments $g_1, \dots, g_n$. Each one is extended by up to $\tau$ at both ends, clipped against $F$, to give a flight segment with endpoints $a_i, b_i$.

**Objective.** Let $d_F(x, y)$ be the length of the shortest path from $x$ to $y$ inside $F$. For an order $\pi$ and flight directions $\delta$, the route length is

$$L(\pi, \delta) = \sum_{i=1}^{n} \lVert a_i - b_i \rVert + \sum_{i=1}^{n-1} d_F\big(\text{end}(\pi_i), \text{start}(\pi_{i+1})\big)$$

The first sum does not depend on $\pi$ or $\delta$, so reordering only changes the connections. Coverage is unaffected.

## Algorithm

### 1. Plan for a fixed angle

```text
PLAN(P, O, θ, s, c, τ):
    K ← union of buffered obstacles
    T ← survey grid over P at angle θ, spacing s, in back-and-forth order
    if K intersects neither P ⊕ τ nor any line or connection of T:
        return T
    C ← P \ K
    F ← (P ⊕ τ) \ K

    S ← empty list
    for each line t in T:
        for each piece g of CLIP(t, C):
            S.append(g with both ends extended by at most τ inside F)

    if order optimization is enabled and alternate transects are not requested:
        S ← REORDER(S, F)

    route ← S[1]
    for i from 2 to |S|:
        p ← SHORTEST_PATH(end(S[i-1]), start(S[i]), F)
        if p does not exist: return "no safe path"
        route ← route + p + S[i]
    return route
```

`CLIP` collects the parameters where the line meets a boundary edge, including collinear edges, sorts them, and keeps each interval whose midpoint lies in the region.

When requested, the legs from home to the survey and back use `SHORTEST_PATH` in a rectangle around the home position, the survey endpoints and the obstacles, minus $K$. They may leave the survey polygon.

### 2. Detours

```text
SHORTEST_PATH(x, y, F):
    if segment xy lies in F: return [x, y]
    build the visibility graph on the vertices of F, once per F
    connect x and y to every vertex they can see
    return the Dijkstra shortest path from x to y, or none
```

The graph is built only when the first detour is needed and reused for the rest of the plan.

### 3. Reordering

2-opt runs on flight segments, and each connection is priced by its real detour length $d_F$ instead of the straight-line distance.

```text
REORDER(S, F):
    if |S| < 4: return S
    repeat at most 4 times, stopping when a pass finds no improvement:
        for first from 2 to |S| - 1:
            for last from first to min(first + 64, |S| - 1):
                stop if S[last] belongs to a different sweep than S[first]
                old ← d_F(S[first-1].end, S[first].start) + d_F(S[last].end, S[last+1].start)
                low ← ‖S[first-1].end - S[last].end‖ + ‖S[first].start - S[last+1].start‖
                if low + ε ≥ old: continue
                new ← d_F(S[first-1].end, S[last].end) + d_F(S[first].start, S[last+1].start)
                if new + ε < old:
                    reverse S[first..last] and flip each segment's direction
                    go to the next first
    return S
```

- `low` never exceeds `new`, because a straight line is never longer than a detour. Moves that cannot help are rejected without computing a path.
- Detour lengths are cached by endpoint pair.
- The first and last segments stay in place, which preserves the survey entry and exit.
- The primary sweep and the 90° refly sweep are never mixed.

#### Free start and end

With the option `freeEndpoints` (`free_endpoints` in Python, C++ and Rust, `FreeEndpoints` in C#), the first and last segment may change too. It is off by default, so existing missions keep their routes.

```text
REORDER_FREE(S, F, home):
    A ← REORDER(S, F)
    B ← REORDER(S with every line reversed, F)
    for each of A and B:
        repeat at most 4 times, stopping when a pass finds no improvement:
            try the reversals of REORDER, now including the first and last segment
            try to move each run of up to 3 consecutive segments to another gap
                in the same sweep, in either direction
    return A, or B if it is shorter by more than ε
```

A connection before the first or after the last segment costs nothing. If the home legs are planned as well, it costs the straight distance to home instead. Detours of the home legs are not part of the search. The search uses the same window, cache and lower bounds as `REORDER`. A pinned start corner fixes the start, so it switches the option off.

### 4. Angle search

```text
OPTIMIZE(P, O):
    A ← requested angle, a 15° grid, and all survey and obstacle edge directions
        (each edge contributes its parallel and perpendicular)
    evaluate PLAN for every angle in A
    evaluate in 1° steps: ±7° around the best angle, and ±4° around the
        next-best angle that differs from it by at least 5°
    for the two best angles, try all four entry corners
        (skipped if a start corner is pinned or the home approach sets the entry)
    discard candidates with coverage length below 95% of the reference
    return the shortest remaining candidate
```

The coverage reference is $\min(\ell_{\max},\ k \cdot \text{area}(P) / s)$, where $\ell_{\max}$ is the longest coverage found among the candidates and $k$ is 2 with a refly sweep and 1 otherwise. Without this guard, an angle could win simply by covering less. The guard is also applied when ranking candidates between stages. Ties are broken by connection length, then waypoint count, then the smaller absolute angle.

## Properties and limits

- **Clearance.** Planned lines and connections stay outside $K$ in the 2D model, up to the geometric tolerance ($10^{-5}$ m in Python, $10^{-4}$ m elsewhere).
- **Detours are shortest within $F$.** In a polygonal region a shortest path bends only at boundary vertices, so the visibility graph contains it. For circles this holds for the octagon, not the true arc.
- **The full route is not guaranteed to be globally optimal.** The 2-opt search is local and bounded, and the angle search samples candidates.
- **The angle search never returns a longer route than the requested settings** when those settings are feasible, meet the coverage guard and do not have their start corner cleared. This holds for the planner's own route length, which uses a spherical Earth. At 39° latitude that overstates north-south legs relative to east-west legs by about 0.4%, so candidates closer than that can be ranked differently than on the ellipsoid.
- **Free start and end never lengthen the survey route** at a given angle when home legs are off. With home legs the search uses their straight length. In 2 of 114 test missions the total became longer, by at most 0.25%.
- **Deterministic.** The search uses no randomness.
- **Cost.** With $V$ free-space vertices, graph construction tests $O(V^2)$ vertex pairs, each against every boundary edge. Reordering examines at most $4 \cdot 65 \cdot n$ moves. A plan is limited to 1000 segments.
- **Not modelled.** Terrain, wind, vehicle dynamics, moving obstacles and airspace rules. Review every mission before flight.

## Measured results

These figures come from the [benchmark suite](benchmarks/README.md), run with `node benchmarks/run.mjs --full`. The [full tables](benchmarks/results/full/summary.md) and per-field data are in the repository. All fields are synthetic. A separate geometric check confirmed the requested clearance on every route.

### Segment ordering

1133 fields with 1 to 8 obstacles. Every method flies the same survey lines with the same detour routing, so coverage is identical and only the order differs. Reductions are relative to the back-and-forth order.

| Method | Mean route reduction (95% CI) | Median | Fields made longer |
| --- | ---: | ---: | ---: |
| Nearest neighbour | 2.7% (2.2 to 3.3) | 0.6% | 36.0% |
| 2-opt with straight-line distances | 3.2% (2.8 to 3.6) | 0.0% | 1.1% |
| **Ökmen Algorithm** | **5.6% (5.1 to 6.1)** | **2.5%** | **0.0%** |

- **Pricing connections by detour length matters.** Compared with the same 2-opt on straight-line distances, routes are 2.5% shorter on average. They are shorter in 59.4% of fields and longer in 2.6%.
- **The gain depends on the field.** It averages 9.5% on concave fields and under 4% on rectangular and convex ones, and it grows with the number of obstacles. In 28.0% of fields the order did not improve at all.
- **It does not always win.** Nearest neighbour found a shorter route in 19.9% of fields.
- **The search limits cost little.** Removing the pass and window limits shortens routes by a further 0.1% on average.

### Distance from the optimum

On 843 small fields with 4 to 14 segments, an exact solver found the shortest order with the same first and last segment. The Ökmen Algorithm is 0.6% longer on average (95% CI 0.5 to 0.8) and reaches the optimum within 0.1 m in 82.2% of fields. The 95th percentile gap is 4.2% and the worst is 23.3%. The back-and-forth order is already optimal in 75.2% of these small fields.

Keeping the first and last segment in place has its own cost: with a free start and end, the optimum would be 2.4% shorter on average.

### Gain from a free start and end

`freeEndpoints` recovers most of that cost.

| | Default | Free start and end |
| --- | ---: | ---: |
| Mean reduction from the back-and-forth order, 1133 fields (95% CI) | 5.6% (5.1 to 6.1) | 6.9% (6.4 to 7.5) |
| Mean gap to the optimum with the same freedom, 843 small fields (95% CI) | 0.6% (0.5 to 0.8) | 0.4% (0.3 to 0.5) |
| Worst gap | 23.3% | 8.0% |
| Optimal within 0.1 m | 82.2% | 80.9% |
| Planning time at a fixed angle, median | 4 ms | 13 ms |

Compared field by field, the route is 1.5% shorter on average (median 0.7%), shorter in 79.0% of fields and longer in none. Planning takes about three times as long.

### Angle search

On 90 fields, the angle and entry-corner search shortens the route by 2.3% on average (95% CI 1.7 to 3.0) compared with a grid along the longest survey edge. Part of that is not better routing: 1.0 of the 2.3 percentage points comes from flying shorter survey lines, and the area covered falls from 97.9% to 97.3%.

The 95% coverage guard rarely acts. It changed the route in 5 of the 90 fields, and in 4 of them it kept 2.5 to 3.6 percentage points more of the area covered.

### Comparison with Fields2Cover

[Fields2Cover](https://github.com/Fields2Cover/Fields2Cover) [9] is an open-source coverage planner for agricultural vehicles. We ran version 2.1.0 on the first fields of the same suites. The [method](benchmarks/fields2cover/README.md) and [full tables](benchmarks/results/fields2cover/summary.md) are in the repository.

**Its solver orders the same lines slightly better.** On 566 fields both planners got the same survey lines, and every order was flown with the same shortest detours. Negative values are shorter routes than those of the Ökmen Algorithm.

| Ordering method | Start and end | Mean route length (95% CI) | Shorter than Ökmen | Longer |
| --- | --- | ---: | ---: | ---: |
| Fields2Cover, default search | free | 0.0% (−0.2 to 0.2) | 56.0% | 35.5% |
| Fields2Cover, guided search for 1 s | free | −0.8% (−1.0 to −0.7) | 70.7% | 20.1% |
| Its solver with our routed distances | free | −1.7% (−1.9 to −1.5) | 83.6% | 6.4% |
| Its solver with our routed distances | same as ours | −0.9% (−1.1 to −0.8) | 73.0% | 10.8% |

The last row isolates the solver, because costs, start and end are the same. The bounded 2-opt therefore leaves about 0.9% of route length unused on these fields. The solver was given 1 s per field.

**Complete plans are close.** Here each planner places and connects its own lines, without turnaround extensions.

| Plan | Fields | Fields2Cover route length vs Ökmen (95% CI) | Area covered, Fields2Cover | Area covered, Ökmen |
| --- | ---: | ---: | ---: | ---: |
| Same line angle | 532 | −0.7% (−1.0 to −0.4) | 98.7% | 97.9% |
| Each planner chooses the angle | 81 | +2.2% (1.5 to 2.9) | 98.8% | 97.4% |

- **At the same angle Fields2Cover is ahead.** Its routes are slightly shorter and cover slightly more. It may choose where to start and end, which the Ökmen Algorithm may not.
- **With a free angle the Ökmen Algorithm flies shorter routes but covers less.** Most of the difference comes from shorter survey lines, not from shorter connections.
- **Splitting the area into cells did not help Fields2Cover here.** Its routes were then about as long as those of the Ökmen Algorithm at the same angle (−0.3%, 95% CI −0.6 to 0.1) and 6.4% longer with the best angle per cell. They also covered less area than its own plans on the whole area.
- **Fields2Cover did not always connect everything.** On the whole area it returned a complete plan for 98.9% of the fields at the same angle and for all 87 fields with a free angle. With a split into cells it was 96.9% and 93.1%. The comparison only uses fields that the Ökmen Algorithm can connect, so its own share is 100% by construction. Incomplete plans are left out of the averages.

Fields2Cover is made for tractors that travel along field and obstacle borders. These results describe its use for a drone survey, not its quality in agriculture.

### Comparison with the planner of Bähnemann et al.

[polygon_coverage_planning](https://github.com/ethz-asl/polygon_coverage_planning) [4] was made for drones. It splits the free area into cells, chooses a sweep direction for each cell and orders the cells with a solver for the generalized travelling salesman problem. We ran it on 87 fields of the angle suite, where both planners choose their own line angles, start and end. The [method](benchmarks/polygon_coverage/README.md) and [full tables](benchmarks/results/polygon_coverage/summary.md) are in the repository.

The table covers the 76 fields where every setting returned a complete plan. Route lengths are relative to the Ökmen Algorithm with free start and end.

| Setting of Bähnemann et al. | Route length (95% CI) | Shorter than Ökmen | Area covered, Bähnemann et al. | Area covered, Ökmen |
| --- | ---: | ---: | ---: | ---: |
| Default, first line on the border | +30.9% (26.1 to 36.0) | 0.0% | 97.8% | 97.3% |
| Lines half a spacing inside | +20.4% (15.3 to 25.9) | 15.8% | 95.1% | 97.3% |
| Half a spacing inside, neighbouring cells offset | +3.7% (0.8 to 7.0) | 59.2% | 90.5% | 97.3% |

- **With one or two obstacles its best setting flies shorter routes but covers less.** They are 4.0% shorter on average and cover 91.3% instead of 97.5%. If the camera also recorded on the connections, it would cover 94.2%, and the route length per covered area would be about the same (−0.6%).
- **With four or eight obstacles the Ökmen Algorithm flies shorter routes.** The best setting of the other planner is then 13.2% longer on average and covers less. Every obstacle adds cells, and every cell adds turns and connections.
- **It turns more often.** Its plans have 134 to 149 turns on average, against 57.
- **That best setting failed on 11 of the 87 fields.** The other two settings returned a complete plan on all of them.
- **Planning times are similar.** The medians are 0.7 to 1.4 s against 0.9 s, and the slowest fields took 11 to 14 s against 28 s. The implementations use different languages.

We minimized its route length. Its own default is flight time, which would favour plans with fewer turns.

### Planning time

At a fixed angle, a plan takes a median of 4 ms and a 95th percentile of 106 ms, or 13 ms and 296 ms with a free start and end. The angle search takes a median of 0.7 s, and the slowest field took 29 s, with 12 searches running in parallel. Measured in JavaScript on an Intel Core i9-13900H.

### Worked example

A 100 × 100 m field with an 80 × 20 m central obstacle, 10 m spacing, 2 m clearance and a grid angle of 0°:

| Configuration | Route | Coverage |
| --- | ---: | ---: |
| Clipping and shortest detours only | 1442.4 m | 806.5 m |
| With `REORDER` | 1092.6 m (−24.3%) | 806.5 m |

This layout favours reordering and is not typical. Only 6.7% of the benchmark fields improved by 20% or more.

### Not yet measured

Only two published planners have been compared so far. The Ökmen Algorithm has not been tested on real survey sites, and battery savings have not been measured in flight.

## Related work

Coverage path planning around obstacles is an established research area. Galceran and Carreras [1] survey the field, and Cabreira et al. [2] cover UAVs specifically. Boustrophedon decomposition [3] divides the free space into cells and sweeps each one. Bähnemann et al. [4] choose the sweep direction per cell and order the cells as a generalized travelling salesman problem, including obstacles during transitions. Fields2Cover [9] is an open-source library with swath generation, decomposition and route planning for agricultural vehicles.

The Ökmen Algorithm does not decompose the area into cells. It keeps a single grid angle, cuts the lines at the buffered obstacles, and reorders the resulting segments directly using routed distances. This keeps the pattern compatible with ordinary survey grids, but a single angle can be a poor fit for fields where different regions favour different directions. The [comparison](#comparison-with-the-planner-of-bähnemann-et-al) shows where each approach is ahead.

## Implementations

| Language | `CLIP`, `SHORTEST_PATH`, `REORDER` | `PLAN` | `OPTIMIZE` |
| --- | --- | --- | --- |
| [JavaScript](planner.js) | `SurveyPathPlanner` | `planSurvey` | `findOptimalSurveyPlan` |
| [Python](python/survey_obstacle_planner/planner.py) | `SurveyPathPlanner` | `plan_survey` | `optimize_survey` |
| [C++20](cpp/src/planner.cpp) | `SurveyPathPlanner` | `plan_survey` | `optimize_survey` |
| [Rust](rust/src/planner.rs) | `SurveyPathPlanner` | `plan_survey` | `optimize_survey` |
| [C#](csharp/src/SurveyObstaclePlanner/SurveyPlanner.cs) | `SurveyPathPlanner` | `PlanSurvey` | `OptimizeSurvey` |

## Citing

Use the metadata in [CITATION.cff](CITATION.cff), or:

```bibtex
@software{okmen_algorithm_2026,
  author  = {{\"O}kmen, Batuhan},
  title   = {Survey Obstacle Planner: Reference Implementation of the {\"O}kmen Survey Planning Algorithm},
  year    = {2026},
  url     = {https://github.com/flavves/survey-obstacle-web},
  license = {MIT}
}
```

Please also state the release you used.

## References

1. E. Galceran and M. Carreras, "A survey on coverage path planning for robotics," *Robotics and Autonomous Systems*, 61(12), 1258–1276, 2013.
2. T. M. Cabreira, L. B. Brisolara and P. R. Ferreira Jr., "Survey on Coverage Path Planning with Unmanned Aerial Vehicles," *Drones*, 3(1), 4, 2019. [doi:10.3390/drones3010004](https://doi.org/10.3390/drones3010004)
3. H. Choset, "Coverage of Known Spaces: The Boustrophedon Cellular Decomposition," *Autonomous Robots*, 9(3), 247–253, 2000.
4. R. Bähnemann et al., "Revisiting Boustrophedon Coverage Path Planning as a Generalized Traveling Salesman Problem," 2019. [arXiv:1907.09224](https://arxiv.org/abs/1907.09224)
5. T. Lozano-Pérez and M. A. Wesley, "An algorithm for planning collision-free paths among polyhedral obstacles," *Communications of the ACM*, 22(10), 560–570, 1979. (Visibility graphs)
6. E. W. Dijkstra, "A note on two problems in connexion with graphs," *Numerische Mathematik*, 1, 269–271, 1959.
7. G. A. Croes, "A method for solving traveling-salesman problems," *Operations Research*, 6(6), 791–812, 1958. (2-opt)
8. B. R. Vatti, "A generic solution to polygon clipping," *Communications of the ACM*, 35(7), 56–63, 1992. (Basis of Clipper)
9. G. Mier, J. Valente and S. de Bruin, "Fields2Cover: An Open-Source Coverage Path Planning Library for Unmanned Agricultural Vehicles," *IEEE Robotics and Automation Letters*, 8(4), 2166–2172, 2023. [doi:10.1109/LRA.2023.3248439](https://doi.org/10.1109/LRA.2023.3248439)
