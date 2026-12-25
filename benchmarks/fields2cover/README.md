# Comparison with Fields2Cover

[Fields2Cover](https://github.com/Fields2Cover/Fields2Cover) is an open-source coverage path planning library for agricultural vehicles (Mier et al., [IEEE RA-L 2023](https://doi.org/10.1109/LRA.2023.3248439)). This directory runs version 2.1.0 on the synthetic fields of the [main benchmark](../README.md) and compares it with the Ökmen Algorithm.

```bash
docker build -t okmen-bench-fields2cover:2.1.0 benchmarks/fields2cover
node benchmarks/fields2cover/compare.mjs
```

The image pins the base image, OR-Tools 9.9 and the Fields2Cover source release by checksum. The container runs without network access. Results go to `benchmarks/results/fields2cover/`.

## What is compared

**Order of the same survey lines.** Both planners get the same clipped lines and the same free area. Whatever order comes back is flown with our shortest detours, so only the order and the line directions differ.

| Method | Costs used for ordering | Solver | Start and end |
| --- | --- | --- | --- |
| Fields2Cover, default search | its own: travel along the area borders | OR-Tools, automatic search | free |
| Fields2Cover, guided search | its own | OR-Tools, guided local search for 1 s | free |
| Its solver with our routed distances | our shortest detours | guided local search for 1 s | free, or the same as ours |

The last method is not something Fields2Cover does by itself. It separates the quality of the solver from the travel model.

**Complete plans.** Each planner receives only the free area, the line spacing and, in the first of the two tables, the line angle. It places its own lines and connects them in its own way. Fields2Cover runs in two ways, both with guided search for 1 s:

- on the whole area
- after its boustrophedon decomposition into cells. As in the library's own tutorial, the lines come from the cells and the route is planned on the area before the split.

In the second table Fields2Cover chooses the angle with its modified swath-count objective, and the Ökmen Algorithm uses its angle search.

Route length, clearance, turns and covered area are measured by [the same independent checks](../checks.mjs) for both. The length of every Fields2Cover plan is also compared with the length that it reports.

The fields are the first ones of each suite of the main benchmark, so the results can be matched field by field. The guided search stops after a fixed time. Repeated runs can therefore differ slightly, and a slower machine gives it fewer steps.

## How to read the results

- Fields2Cover is made for tractors. Its vehicles travel along the borders of the area and of the obstacles, not across the field. A drone does not have this restriction. The tables show how the library does at this different job, not how good it is at its own.
- Fields2Cover chooses where to start and end. The Ökmen Algorithm keeps the first and last line fixed. This favours Fields2Cover, so the tables name the rule that each method uses.
- The free area already has the clearance around obstacles removed, so Fields2Cover needs no obstacle handling of its own. No headland is reserved.
- Fields2Cover does not link the border of one obstacle to the border of another. When it finds no way between two lines, it returns an empty connection. At rare angles its split into cells also loses an obstacle. Such plans count as incomplete and are left out of the averages.
- Only fields that the Ökmen Algorithm can connect are used, so it always has a complete plan. On the other fields the free area is cut into parts, and Fields2Cover was not tried.
- Turning radius is ignored for both.
- Complete plans use no turnaround extensions because Fields2Cover does not have them.
- All fields are synthetic and come from the author of the Ökmen Algorithm.
