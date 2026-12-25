# Survey Obstacle Planner — Pure C++20 Library (Qt-Free)

Standalone **C++20** implementation of the obstacle-avoiding UAV survey mission planner with **zero Qt dependencies**.

Implements the **[Ökmen Algorithm](https://github.com/flavves/survey-obstacle-web/blob/main/ALGORITHM.md)** by Batuhan Ökmen.

Uses **Clipper2** (Boost 1.0 license, fetched automatically via CMake `FetchContent` or linked from system `find_package(Clipper2)`) for 2D polygon CSG and delivers deterministic algorithmic parity with the JavaScript (`npm`) and Python (`PyPI`) packages:

- WGS84 ECEF ↔ Local NED tangent plane projection (`LocalProjection`)
- 2D polygon & circular obstacle avoidance (miter inflation + 8-sided circumscribed octagons)
- Lazy Visibility Graph + Dijkstra shortest collision-free transitions
- Bounded 2-Opt coverage segment reordering
- Uniform boundary inset & per-vertex shrink/expand with bowtie protection
- Pinned start corner selection (`start_vertex_index`)
- Automatic optimal angle search (`optimize_survey`) with 95% coverage completeness guard
- Camera Overlap / GSD footprint calculator (`compute_camera_footprint`)
- Multi-battery mission splitting with obstacle-avoiding swap legs (`split_mission_by_battery`)
- Time-parameterized simulation track & pose sampling (`build_simulation_track`, `sample_simulation_track`)
- Native exporters with zero JSON/XML dependencies: **KML 2.2**, **GeoJSON**, **QGroundControl `.plan`**, **MAVLink `QGC WPL 110`**

## Build & Test

```bash
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build -j
ctest --test-dir cpp/build --output-on-failure
./cpp/build/basic_survey
```

## CMake `FetchContent` Integration

```cmake
include(FetchContent)
FetchContent_Declare(
  survey_obstacle_planner
  GIT_REPOSITORY https://github.com/flavves/survey-obstacle-web.git
  GIT_TAG main
  SOURCE_SUBDIR cpp
)
set(SURVEY_PLANNER_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(SURVEY_PLANNER_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(survey_obstacle_planner)

target_link_libraries(my_app PRIVATE survey_obstacle_planner::survey_obstacle_planner)
```

## Minimal C++20 Example

```cpp
#include <iostream>
#include "survey_obstacle_planner/export.hpp"
#include "survey_obstacle_planner/planner.hpp"

int main() {
    using namespace survey_obstacle_planner;

    MissionInput mission;
    mission.survey_polygon = {
        {37.9512, 32.5648},
        {37.9514, 32.5675},
        {37.9498, 32.5677},
        {37.9496, 32.5650},
    };
    mission.obstacles = {
        CircleObstacle{{37.9505, 32.5663}, 18.0, "Tower"},
    };
    mission.options.spacing = 18.0;
    mission.options.clearance = 2.0;

    const OptimizationResult opt = optimize_survey(mission);
    if (opt.ok && opt.result.stats.has_value()) {
        std::cout << "Best angle: " << opt.best_angle
                  << " deg | Total: " << opt.result.stats->total_distance << " m\n";
        std::string plan_json = export_qgc_plan(opt.result, mission);
    }
}
```
