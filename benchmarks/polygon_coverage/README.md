# Comparison with the planner of Bähnemann et al.

[polygon_coverage_planning](https://github.com/ethz-asl/polygon_coverage_planning) is the published implementation of Bähnemann et al., "Revisiting Boustrophedon Coverage Path Planning as a Generalized Traveling Salesman Problem" ([arXiv:1907.09224](https://arxiv.org/abs/1907.09224)). It splits the free area into cells, prepares several sweeps per cell in different directions, and lets a solver for the generalized travelling salesman problem pick one sweep per cell and the order of the cells. This directory runs it on the synthetic fields of the [main benchmark](../README.md) and compares it with the Ökmen Algorithm.

```bash
docker build -t okmen-bench-polygon-coverage:e4e977e benchmarks/polygon_coverage
node benchmarks/polygon_coverage/compare.mjs
```

The image pins the ROS Noetic base image and the commit of the planner. The solver source is downloaded during the build and checked against the MD5 that the authors pinned. The container runs without network access. Results go to `benchmarks/results/polygon_coverage/`.

**Licences.** The planner is GPL-3.0, so [`driver/`](driver), which links it, is GPL-3.0-or-later. Its solver GK MA (Gutin and Karapetyan) is free of charge for non-commercial use only. Neither is part of the published packages, and the Ökmen Algorithm uses no code from them.

## What is compared

Both planners get the free area with the clearance around obstacles already removed, and the same line spacing. Each one chooses its line angles, places its own lines and connects them in its own way. The fields are those of the angle suite of the main benchmark without turnaround extensions.

| Method | Settings |
| --- | --- |
| Ökmen Algorithm, angle search | defaults, so the start and end follow from the back-and-forth order |
| Ökmen Algorithm, free start and end | the same with `freeEndpoints` |
| Bähnemann et al., default lines | `wall_distance: 0`, `offset_polygons: false`, as in the configuration file of the repository |
| Bähnemann et al., lines half a spacing inside | `wall_distance` of half a line spacing |
| Bähnemann et al., cells offset | the same with `offset_polygons: true`, which removes lines that two neighbouring cells would both fly |

By default the planner puts its first line on the border of the area. A survey camera covers half a spacing to each side, so half of that line's footprint lies outside. The other two settings start half a spacing inside, as the Ökmen Algorithm does. They are the fairer comparison.

The [driver](driver/plan_one.cc) calls the public classes of the planner in the order of its own `solve` function and also returns the sweeps and connections separately. Two things differ from the ROS node:

- **Cost.** It minimizes route length. The default of the ROS node is flight time with a velocity and acceleration limit.
- **Start and end.** The planner needs a start and a goal. The driver gives one point inside the area for both, makes every path to and from it free, and leaves these two legs out. The planner can therefore start and end wherever it likes.

Route length, clearance, turns and covered area are measured by [the same independent checks](../checks.mjs) for both. A part of a sweep counts as a survey line when it runs along the sweep direction. Everything else is a connection.

## How to read the results

- Compare the planner of Bähnemann et al. with the Ökmen Algorithm with free start and end. Both may then choose where to start.
- Every obstacle splits the area into more cells, and every cell adds turns and lines along its borders. The fields here have 1 to 8 obstacles, so the summary also lists the results by number of obstacles.
- The planner minimizes the route for the sweeps it generates. It has no coverage guard, and the covered area is given next to the route length.
- Fields where the Ökmen Algorithm finds no route at the longest-edge angle were not given to the planner and do not count.
- Its geometry uses exact arithmetic in C++ and its solver is written in C#, while the Ökmen Algorithm was measured in JavaScript. The planning times describe these implementations, not the methods.
- All fields are synthetic and come from the author of the Ökmen Algorithm.
