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
    if K does not intersect P ⊕ τ:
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

- **Clearance.** Planned lines and connections stay outside $K$ in the 2D model, up to the geometric tolerance ($10^{-4}$ m in JavaScript, $10^{-5}$ m elsewhere).
- **Detours are shortest within $F$.** In a polygonal region a shortest path bends only at boundary vertices, so the visibility graph contains it. For circles this holds for the octagon, not the true arc.
- **The full route is not guaranteed to be globally optimal.** The 2-opt search is local and bounded, and the angle search samples candidates.
- **The angle search never returns a longer route than the requested settings** when those settings are feasible, meet the coverage guard and do not have their start corner cleared.
- **Deterministic.** The search uses no randomness.
- **Cost.** With $V$ free-space vertices, graph construction tests $O(V^2)$ vertex pairs, each against every boundary edge. Reordering examines at most $4 \cdot 65 \cdot n$ moves. A plan is limited to 1000 segments.
- **Not modelled.** Terrain, wind, vehicle dynamics, moving obstacles and airspace rules. Review every mission before flight.

## Measured example

A 100 × 100 m field with an 80 × 20 m central obstacle, 10 m spacing, 2 m clearance and a grid angle of 0°:

| Configuration | Route | Coverage |
| --- | ---: | ---: |
| Clipping and shortest detours only | 1442.4 m | 806.5 m |
| With `REORDER` | 1092.6 m (−24.3%) | 806.5 m |

This compares the Ökmen Algorithm with its own unoptimized order on one synthetic field. It has not yet been benchmarked against other published planners, and battery savings have not been measured in flight.

## Related work

Coverage path planning around obstacles is an established research area. Galceran and Carreras [1] survey the field, and Cabreira et al. [2] cover UAVs specifically. Boustrophedon decomposition [3] divides the free space into cells and sweeps each one. Bähnemann et al. [4] choose the sweep direction per cell and order the cells as a generalized travelling salesman problem, including obstacles during transitions.

The Ökmen Algorithm does not decompose the area into cells. It keeps a single grid angle, cuts the lines at the buffered obstacles, and reorders the resulting segments directly using routed distances. This keeps the pattern compatible with ordinary survey grids, but a single angle can be a poor fit for fields where different regions favour different directions.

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
