// Plans one field with polygon_coverage_planning (Bähnemann et al.) through its public classes.
// Usage: plan_one task.json result.json
// This program links GPL-3.0 code, so this directory is licensed under GPL-3.0-or-later.
#include <algorithm>
#include <chrono>
#include <fstream>
#include <memory>

#include <nlohmann/json.hpp>

#include <polygon_coverage_geometry/sweep.h>
#include <polygon_coverage_geometry/weakly_monotone.h>
#include <polygon_coverage_planners/graphs/sweep_plan_graph.h>
#include <polygon_coverage_planners/sensor_models/line.h>
#include <polygon_coverage_solvers/gk_ma.h>

using json = nlohmann::json;
using namespace polygon_coverage_planning;
using sweep_plan_graph::NodeProperty;
using sweep_plan_graph::SweepPlanGraph;

namespace {

Polygon_2 makeRing(const json& points, CGAL::Orientation orientation) {
  Polygon_2 ring;
  for (const auto& p : points) ring.push_back(Point_2(p[0].get<double>(), p[1].get<double>()));
  if (!ring.is_simple()) throw std::runtime_error("ring is not simple");
  if (ring.orientation() != orientation) ring.reverse_orientation();
  return ring;
}

json toJson(const std::vector<Point_2>& points) {
  json out = json::array();
  for (const auto& p : points) out.push_back({CGAL::to_double(p.x()), CGAL::to_double(p.y())});
  return out;
}

bool samePath(const std::vector<Point_2>& a, const std::vector<Point_2>& b) {
  return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin(), [](const Point_2& p, const Point_2& q) {
           return CGAL::to_double(CGAL::squared_distance(p, q)) < 1e-12;
         });
}

// The library does not store the line direction of a sweep, so sweep the cell again and compare.
json lineDirection(const Polygon_2& cell, double distance, const std::vector<Point_2>& waypoints) {
  const visibility_graph::VisibilityGraph visibility(cell);
  const std::vector<Point_2> reversed(waypoints.rbegin(), waypoints.rend());
  for (const auto& dir : getAllSweepableEdgeDirections(cell)) {
    for (const bool counter_clockwise : {true, false}) {
      std::vector<Point_2> sweep;
      if (computeSweep(cell, visibility, distance, dir, counter_clockwise, &sweep) &&
          (samePath(sweep, waypoints) || samePath(sweep, reversed))) {
        return {CGAL::to_double(dir.dx()), CGAL::to_double(dir.dy())};
      }
    }
  }
  throw std::runtime_error("line direction not found");
}

json plan(const json& task) {
  PolygonWithHoles polygon(makeRing(task["polygon"][0], CGAL::COUNTERCLOCKWISE));
  for (size_t i = 1; i < task["polygon"].size(); ++i) {
    polygon.add_hole(makeRing(task["polygon"][i], CGAL::CLOCKWISE));
  }
  const double distance = task["spacing"];
  // The planner needs a start and a goal. Free ends use one point for both, and every path from or
  // to that point costs nothing. The caller drops these two legs.
  auto free_point = std::make_shared<Point_2>(task["start"][0].get<double>(), task["start"][1].get<double>());

  SweepPlanGraph::Settings settings;
  settings.polygon = polygon;
  settings.cost_function = [free_point](const std::vector<Point_2>& path) {
    if (path.front() == *free_point || path.back() == *free_point) return 0.0;
    return computeEuclideanPathCost(path);
  };
  settings.sensor_model = std::make_shared<Line>(distance, 0.0);
  settings.decomposition_type = DecompositionType::kBCD;
  settings.wall_distance = task["wall_distance"].get<double>();
  settings.offset_polygons = task["offset_polygons"];
  settings.sweep_single_direction = task["single_direction"];
  SweepPlanGraph graph(settings);
  if (!graph.isInitialized()) throw std::runtime_error("no sweep plan graph");

  // From here on this follows SweepPlanGraph::solve, but keeps the sweeps and connections apart.
  const size_t cells = graph.getDecompositionSize();
  NodeProperty start, goal;
  if (!graph.createNodeProperty(cells, *free_point, &start)) throw std::runtime_error("no start node");
  *free_point = start.waypoints.front();  // moved into the area if it was outside
  if (!graph.createNodeProperty(cells, *free_point, &start) ||
      !graph.createNodeProperty(cells + 1, *free_point, &goal) || !graph.addStartNode(start) ||
      !graph.addGoalNode(goal)) {
    throw std::runtime_error("no start or goal node");
  }
  const size_t start_id = graph.size() - 2;
  const size_t goal_id = graph.size() - 1;
  std::vector<std::vector<int>> clusters;
  if (!graph.getClusters(&clusters)) throw std::runtime_error("no clusters");
  gk_ma::GkMa& solver = gk_ma::GkMa::getInstance();
  solver.setSolver(gk_ma::Task(graph.getAdjacencyMatrix(), clusters));
  if (!solver.solve()) throw std::runtime_error("GTSP solver failed");
  const std::vector<int> found = solver.getSolution();
  std::vector<size_t> order(found.begin(), found.end());
  const auto first = std::find(order.begin(), order.end(), start_id);
  if (first == order.end()) throw std::runtime_error("start node missing");
  std::rotate(order.begin(), first, order.end());
  if (order.back() != goal_id) throw std::runtime_error("goal node is not last");

  json result = {{"cells", cells}, {"nodes", graph.size()}, {"sweeps", json::array()}, {"directions", json::array()}, {"connections", json::array()}};
  const std::vector<Polygon_2> decomposition = graph.getDecomposition();
  for (size_t i = 1; i + 1 < order.size(); ++i) {
    const NodeProperty* node = graph.getNodeProperty(order[i]);
    result["sweeps"].push_back(toJson(node->waypoints));
    result["directions"].push_back(lineDirection(decomposition[node->cluster], distance, node->waypoints));
    if (i + 2 == order.size()) break;
    const auto* edge = graph.getEdgeProperty({order[i], order[i + 1]});
    if (edge == nullptr) throw std::runtime_error("connection missing");
    result["connections"].push_back(toJson(edge->waypoints));
  }
  return result;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) return 2;
  json task;
  std::ifstream(argv[1]) >> task;
  const auto started = std::chrono::steady_clock::now();
  json result;
  try {
    result = plan(task);
  } catch (const std::exception& error) {
    result = {{"error", error.what()}};
  }
  result["ms"] = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
  std::ofstream(argv[2]) << result;
  std::quick_exit(0);  // skip the mono shutdown
}
