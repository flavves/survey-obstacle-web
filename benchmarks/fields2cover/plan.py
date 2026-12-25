"""Plans survey fields with Fields2Cover. Reads tasks as JSON on stdin and writes one JSON result per line.

Task modes:
  order   the swaths are given; Fields2Cover chooses their order and directions with its own border-ring costs
  solver  as above, but with the endpoint-to-endpoint costs given in the task
  plan    Fields2Cover also generates the swaths, from the free area, the line angle and the spacing
"""
import json
import math
import multiprocessing
import os
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import fields2cover as f2c

SCALE = 1000  # costs are integers, in millimetres
UNREACHABLE = 10**10
TIME_LIMIT = 60  # seconds per task


def ring(points):
    closed = points + points[:1]
    return f2c.LinearRing(f2c.VectorPoint([f2c.Point(x, y) for x, y in closed]))


def make_cells(polygons):
    cells = f2c.Cells()
    for polygon in polygons:
        cell = f2c.Cell(ring(polygon[0]))
        for hole in polygon[1:]:
            cell.addRing(ring(hole))
        cells.addGeometry(cell)
    return cells


def make_swath(line, width, index):
    x1, y1, x2, y2 = line
    return f2c.Swath(f2c.LineString(f2c.VectorPoint([f2c.Point(x1, y1), f2c.Point(x2, y2)])), width, index)


def xy(point):
    return [point.getX(), point.getY()]


def swaths_in_order(route):
    for i in range(route.sizeVectorSwaths()):
        group = route.getSwaths(i)
        for j in range(group.size()):
            yield group.at(j)


def plan_order(task):
    swaths = f2c.Swaths()
    for i, line in enumerate(task["swaths"]):
        swaths.push_back(make_swath(line, task["width"], i))
    by_cells = f2c.SwathsByCells()
    by_cells.push_back(swaths)
    route = f2c.RP_RoutePlannerBase().genRoute(
        make_cells(task["polygons"]), by_cells, False, 1e-4, True, task["seconds"], task["guided"])
    order = []
    for swath in swaths_in_order(route):
        x1, y1, x2, y2 = task["swaths"][swath.getId()]
        x, y = xy(swath.startPoint())
        order.append(2 * swath.getId() + (math.hypot(x - x1, y - y1) > math.hypot(x - x2, y - y2)))
    return {"order": order}


def plan_solver(task):
    """Runs the route solver on a graph with the same layout as createCoverageGraph."""
    count = len(task["costs"])
    graph = f2c.Graph2D()
    ends = [f2c.Point(i, 0) for i in range(count)]
    middles = [f2c.Point(i, 1) for i in range(count // 2)]
    depot = f2c.Point(0, 2)
    for i, middle in enumerate(middles):
        graph.addEdge(ends[2 * i], middle, 0)
        graph.addEdge(ends[2 * i + 1], middle, 0)
    for a in range(count):
        for b in range(a):
            if a >> 1 != b >> 1:
                cost = task["costs"][a][b]
                graph.addEdge(ends[a], ends[b], UNREACHABLE if cost is None else round(cost * SCALE))
    # The last point is the depot. Fixed ends allow only one way out of it and one way back.
    for point in ([ends[0], ends[-1]] if task["fixed_ends"] else ends):
        graph.addEdge(point, depot, 0)
    nodes = list(f2c.RP_RoutePlannerBase().computeBestRoute(graph, False, task["seconds"], task["guided"]))
    points = [xy(graph.indexToNode(node)) for node in nodes]
    order = [round(points[i][0]) for i in range(0, len(points), 3)]
    return {"order": order}


def plan_whole(task):
    area = make_cells(task["polygons"])
    cells = area
    generator = f2c.SG_BruteForce()
    if task["decompose"]:
        decomposition = f2c.DECOMP_Boustrophedon()
        decomposition.setSplitAngle(task["angle"])
        cells = decomposition.decompose(area)
    if task["best_angle"]:
        swaths = generator.generateBestSwaths(f2c.OBJ_NSwathModified(), task["width"], cells)
    else:
        swaths = generator.generateSwaths(task["angle"], task["width"], cells)
    # As in the library's decomposition tutorial, the route is planned on the area before the split.
    route = f2c.RP_RoutePlannerBase().genRoute(area, swaths, False, 1e-4, True, task["seconds"], task["guided"])
    connections = [[xy(c.getGeometry(i)) for i in range(c.size())] for c in route.getConnections()]
    groups = [[[xy(s.startPoint()), xy(s.endPoint())] for s in (group.at(j) for j in range(group.size()))]
              for group in (route.getSwaths(i) for i in range(route.sizeVectorSwaths()))]
    return {"connections": connections, "swaths": groups, "generated": swaths.sizeTotal(), "length": route.length(),
            "area_change": cells.area() - area.area()}


MODES = {"order": plan_order, "solver": plan_solver, "plan": plan_whole}


def run(task, pipe):
    started = time.perf_counter()
    try:
        result = MODES[task["mode"]](task)
    except Exception as error:  # one failing field must not lose the others
        result = {"error": f"{type(error).__name__}: {error}"}
    pipe.send({**result, "ms": 1000 * (time.perf_counter() - started)})


def run_isolated(task):
    """Uses one process per task, so a crash or an endless loop in the native library costs only that task."""
    receiver, sender = multiprocessing.Pipe(duplex=False)
    process = multiprocessing.Process(target=run, args=(task, sender))
    process.start()
    sender.close()
    try:
        result = receiver.recv() if receiver.poll(TIME_LIMIT) else {"error": f"no answer within {TIME_LIMIT} s"}
    except EOFError:
        process.join()
        result = {"error": f"crashed with code {process.exitcode}"}
    process.kill()
    process.join()
    return {"id": task["id"], "method": task["method"], **result}


def main():
    tasks = json.load(sys.stdin)
    with ThreadPoolExecutor(int(os.environ.get("WORKERS", "1"))) as pool:
        for result in pool.map(run_isolated, tasks):
            print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
