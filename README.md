# Survey Obstacle Planner

[![PyPI version](https://img.shields.io/pypi/v/survey-obstacle-planner.svg)](https://pypi.org/project/survey-obstacle-planner/)
[![npm version](https://img.shields.io/npm/v/survey-obstacle-planner.svg)](https://www.npmjs.com/package/survey-obstacle-planner)
[![crates.io version](https://img.shields.io/crates/v/survey-obstacle-planner.svg)](https://crates.io/crates/survey-obstacle-planner)
[![Python versions](https://img.shields.io/pypi/pyversions/survey-obstacle-planner.svg)](https://pypi.org/project/survey-obstacle-planner/)
[![Live Web App](https://img.shields.io/badge/Live%20Web%20App-planner.batuhanokmen.com-22c55e)](https://planner.batuhanokmen.com/)
[![Tests](https://github.com/flavves/survey-obstacle-web/actions/workflows/test.yml/badge.svg)](https://github.com/flavves/survey-obstacle-web/actions/workflows/test.yml)
[![Translate on Crowdin](https://img.shields.io/badge/Translate-Crowdin-2e3340?logo=crowdin)](https://crowdin.com/project/survey-obstacle-planner)
[![License: MIT](https://img.shields.io/badge/License-MIT-facc15.svg)](https://github.com/flavves/survey-obstacle-web/blob/main/LICENSE)

**English** | [Türkçe](https://github.com/flavves/survey-obstacle-web/blob/main/README.tr.md) | [Live Web App](https://planner.batuhanokmen.com/) | [PyPI](https://pypi.org/project/survey-obstacle-planner/) | [npm](https://www.npmjs.com/package/survey-obstacle-planner) | [crates.io](https://crates.io/crates/survey-obstacle-planner) | [Contribute](https://github.com/flavves/survey-obstacle-web/blob/main/CONTRIBUTING.md) | [Translate on Crowdin](https://crowdin.com/project/survey-obstacle-planner)

![Survey Obstacle Planner — obstacle-avoiding UAV survey transects, clearance halos, and detour routing](https://planner.batuhanokmen.com/og-preview.png)

**Survey Obstacle Planner** (`survey-obstacle-planner`) is an open-source, deterministic **UAV / drone survey mission planner and multi-format flight-plan converter** that routes parallel survey transects around polygon and circular exclusion obstacles — available as a **zero-backend browser application** ([planner.batuhanokmen.com](https://planner.batuhanokmen.com/)), **native iPhone app (`ios/`, iOS 17+ SwiftUI)**, **Python library & CLI (`PyPI`)**, **JavaScript / TypeScript package (`npm`)**, **pure C++20 Qt-free library (`CMake`)**, **pure safe Rust crate (`rust/`)**, **pure C# / .NET Standard 2.0 library (`csharp/`)**, and **ROS 2 wrapper node (`ament_python`)**.

Its planning engine is the **[Ökmen Algorithm](https://github.com/flavves/survey-obstacle-web/blob/main/ALGORITHM.md)** (in full, the Ökmen Survey Planning Algorithm), an obstacle-aware UAV coverage path planning algorithm developed by **Batuhan Ökmen** that combines visibility-graph obstacle avoidance, adaptive survey angle selection, and route optimization.

Design your survey area and no-fly obstacles in any standard GCS or GIS tool (**QGroundControl `.plan`**, **KML 2.2**, **GeoJSON**, **MAVLink WPL 110**), automatically compute the shortest collision-free route (with Visibility Graph + Dijkstra + 2-Opt + automatic optimal grid-angle search), and export ready-to-fly missions for **PX4**, **ArduPilot**, **QGroundControl**, **Mission Planner**, **QGIS**, **Google Earth**, or **DJI** workflows.

## Browser SDK and REST API without installation

[Try locally in the browser](https://planner.batuhanokmen.com/api-docs/) · [Live API and Swagger UI](https://survey-obstacle-api.flavves.workers.dev/docs) · [API guide](https://github.com/flavves/survey-obstacle-web/blob/main/api/README.md)

The browser SDK computes the route on your device. Use `[latitude, longitude]` for mission coordinates. GeoJSON and KML use longitude first.

```html
<script src="https://planner.batuhanokmen.com/sdk.js"></script>
<script>
  SurveyPlanner.plan({
    surveyPolygon: [[39.92, 32.85], [39.921, 32.85], [39.921, 32.852], [39.92, 32.852]],
    altitude: 50, spacing: 20
  }).then(result => console.log(result.route));
</script>
```

The REST API processes your file on Cloudflare. This example submits KML and downloads an optimized DJI KMZ mission.

```sh
curl --fail-with-body https://survey-obstacle-api.flavves.workers.dev/v1/plan \
  -F file=@survey.kml -F altitude=50 -F optimize=true -F format=kmz -o survey.kmz
```

## Why Survey Obstacle Planner?

- **Automatic Exclusion GeoFence Avoidance:** Clips survey transects cleanly around concave/convex polygon obstacles and circular keep-out zones with configurable safety clearance, routing transitions safely around obstacles rather than flying through them.
- **Auto-Optimal Grid Angle & 2-Opt Route Shortening:** Searches polygon and obstacle edge orientations with 1° fine refinement and bounded 2-Opt segment reordering to minimize total flight distance and battery consumption.
- **Boundary Inset & Per-Corner Control:** Shrink the entire survey boundary inward uniformly, adjust individual corners inward/outward, pin a starting corner, or clear the selection at any time.
- **Autopilot-Ready Camera Triggers:** Emits `MAV_CMD_DO_SET_CAM_TRIGG_DIST` (`206`) ON at `SURVEY_ENTRY` and OFF at `SURVEY_EXIT` and during obstacle detours so cameras never waste frames while bypassing hazards.
- **Lightweight & Deterministic:** Identical results across browser/Node.js JavaScript (`planner.js` + `ClipperLib`), Python (`shapely>=2.0`), pure Qt-free C++20 (`Clipper2`), pure safe Rust (`clipper2-rust`), and pure managed C# `.NET Standard 2.0` (`Clipper2`) — no `pyproj`, GDAL, Qt, or cloud backend required.

## Supported Formats

| Format | Identifier(s) | Extension | Input | Output |
| --- | --- | --- | :---: | :---: |
| **QGroundControl Mission** | `plan`, `qgc` | `.plan` | Yes | Yes |
| **DJI Pilot 2 (WPML 1.0.2)** | `kmz`, `dji`, `wpml` | `.kmz` | — | Yes (multi-wayline) |
| **KML 2.2** (Google Earth / QGIS) | `kml` | `.kml` | Yes (incl. polygon holes) | Yes |
| **GeoJSON** (RFC 7946) | `geojson`, `json` | `.geojson` | Yes (incl. polygon holes) | Yes |
| **MAVLink Waypoints** (`QGC WPL 110`) | `waypoints`, `wpl`, `mavlink` | `.waypoints` | Yes | Yes |
| **GPX 1.1** | `gpx` | `.gpx` | — | Yes |
| **CSV** | `csv` | `.csv` | — | Yes |

## Python Library & CLI

### Installation

```bash
pip install survey-obstacle-planner
```

### Quick Start — Route a Standard Mission File

Pass a QGroundControl `.plan`, `.kml`, `.geojson`, or `.waypoints` file and receive the obstacle-avoiding mission in any supported output format:

```python
from survey_obstacle_planner import route_mission, convert_mission

# 1. Load a QGC .plan with Survey + GeoFence obstacles, automatically find the shortest-distance
#    angle + obstacle-avoiding route, and save as .plan
routed = route_mission(
    "field.plan",
    output_path="field_safe.plan",
    clearance=2.5,       # safety buffer around obstacles (m)
    boundary_inset=3.0,  # inward survey boundary shrink (m)
    auto_optimize=True,  # automatically pick optimal angle for shortest flight distance
)

print(f"Optimal angle: {routed.optimal_angle:.0f}° (active={routed.auto_optimized})")
print(f"Transects: {routed.stats.transect_count}")
print(f"Total distance: {routed.stats.total_distance:.1f} m")
print(f"Saved by 2-Opt: {routed.stats.saved_by_2opt:.1f} m ({routed.stats.saved_by_2opt_percent:.1f}%)")

# Interactive-style overrides: modifying any parameter turns auto_optimized off;
# calling .optimize() returns to the shortest optimal route
custom = routed.with_options(grid_angle=30.0)         # custom.auto_optimized -> False
restored = custom.optimize()                          # restored.auto_optimized -> True

# Pin a start corner or clear the start corner selection, and adjust individual corner margins
from_corner = restored.set_start_vertex(0).set_vertex_offset(0, 6.0)
cleared = from_corner.clear_start_vertex().optimize()

# Export the routed mission to additional formats
cleared.save("field_safe.kml")
cleared.save("field_safe.waypoints")  # MAVLink QGC WPL 110
gpx_xml = cleared.export("gpx")

# 2. Convert directly between standard formats (with obstacle avoidance & optional auto-optimize)
kml_text = convert_mission("field.plan", to_format="kml", output_path="field_safe.kml", auto_optimize=True)

# Convert without obstacle avoidance (preserves fence metadata)
raw_wpl = convert_mission("field.plan", to_format="waypoints", reroute=False)
```

### Programmatic Planning (Without Files)

```python
from survey_obstacle_planner import (
    CircleObstacle,
    GeoPoint,
    PolygonObstacle,
    SurveyOptions,
    plan_survey,
)

survey_polygon = [
    GeoPoint(47.397742, 8.545594),
    GeoPoint(47.397742, 8.546920),
    GeoPoint(47.396843, 8.546920),
    GeoPoint(47.396843, 8.545594),
]

obstacles = [
    PolygonObstacle(
        name="Building",
        vertices=[
            GeoPoint(47.39745, 8.54605),
            GeoPoint(47.39745, 8.54645),
            GeoPoint(47.39715, 8.54645),
            GeoPoint(47.39715, 8.54605),
        ],
    ),
    CircleObstacle(name="Tower", center=GeoPoint(47.39720, 8.54665), radius=12.0),
]

result = plan_survey(
    survey_polygon=survey_polygon,
    obstacles=obstacles,
    options=SurveyOptions(
        grid_angle=15.0,
        spacing=15.0,
        clearance=2.0,
        boundary_inset=4.0,
        vertex_offsets=[6.0, 0.0, 0.0, 0.0],  # extra shrink on corner 0
        start_vertex_index=0,                 # start from corner 0
        altitude=35.0,
        optimize_order=True,
    ),
)

if result.ok:
    for wp in result.waypoints:
        print(wp.seq, wp.coord.lat, wp.coord.lon, wp.coord_type.value)
```

### Command-Line Interface

```bash
# Re-route a QGroundControl .plan around its GeoFence obstacles at the automatically optimal angle
survey-obstacle-planner route field.plan -o field_safe.kml --auto-optimize --clearance 2.5 --inset 3

# Convert KML -> MAVLink WPL 110 with custom spacing, per-corner offsets, and start corner
survey-obstacle-planner convert field.kml -o mission.waypoints --spacing 18 --vertex-offsets 6,0,0,0 --start-vertex 2

# Export directly to DJI Pilot 2 .kmz (WPML 1.0.2) with Mavic 3E camera overlap & multi-battery split
survey-obstacle-planner route field.plan -o field_dji.kmz --altitude 50 --camera mavic3e --front-overlap 80 --side-overlap 70 --max-flight-time 15 --dji-drone mavic3e

# Clear a pinned start corner or convert without re-routing around obstacles
survey-obstacle-planner route field.plan -o optimal.plan --clear-start-vertex --auto-optimize
survey-obstacle-planner convert field.plan -o preview.geojson --no-reroute
```

## JavaScript / TypeScript (`npm`)

Full ESM + CommonJS + TypeScript definitions (`index.d.ts`) wrapping `planner.js` with automatic `ClipperLib` initialization:

```bash
npm install survey-obstacle-planner
```

```ts
import {
  findOptimalSurveyPlan,
  computeCameraFootprint,
  exportToDJIKMZ,
  exportToQGCPlan,
} from "survey-obstacle-planner";

const cam = computeCameraFootprint({ preset: "mavic3e", altitude: 50, frontOverlap: 80, sideOverlap: 70 });
const opt = findOptimalSurveyPlan(
  [
    { lat: 37.9512, lon: 32.5648 },
    { lat: 37.9514, lon: 32.5675 },
    { lat: 37.9498, lon: 32.5677 },
    { lat: 37.9496, lon: 32.5650 },
  ],
  [{ type: "circle", center: { lat: 37.9505, lon: 32.5663 }, radius: 18, name: "Tower" }],
  { spacing: cam.spacing, triggerDistance: cam.triggerDistance, clearance: 2.0, altitude: 50 },
);

console.log(opt.bestAngle, opt.result.stats.totalDistance);
const qgcPlanJson = exportToQGCPlan(opt.result, { surveyPolygon: [], obstacles: [], options: opt.bestOptions });
const djiKmzBytes = exportToDJIKMZ(opt.result, { options: opt.bestOptions, droneProfile: "mavic3e" });
```

## Pure C++20 Library (Qt-Free)

Standalone C++20 implementation under [`cpp/`](https://github.com/flavves/survey-obstacle-web/tree/main/cpp) with **zero Qt dependencies** (uses **Clipper2** via CMake `FetchContent` or system `find_package(Clipper2)`), built-in KML / GeoJSON / QGC `.plan` / MAVLink WPL 110 exporters, and the same routes as the JavaScript version on [shared test cases](https://github.com/flavves/survey-obstacle-web/blob/main/tests/parity/cases.txt):

```bash
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build -j
ctest --test-dir cpp/build --output-on-failure
```

```cpp
#include "survey_obstacle_planner/export.hpp"
#include "survey_obstacle_planner/planner.hpp"

using namespace survey_obstacle_planner;

MissionInput mission;
mission.survey_polygon = {{37.9512, 32.5648}, {37.9514, 32.5675}, {37.9498, 32.5677}, {37.9496, 32.5650}};
mission.obstacles = {CircleObstacle{{37.9505, 32.5663}, 18.0, "Tower"}};
mission.options.spacing = 18.0;
mission.options.clearance = 2.0;

OptimizationResult opt = optimize_survey(mission);
std::string qgc_plan = export_qgc_plan(opt.result, mission);
```

See [`cpp/README.md`](https://github.com/flavves/survey-obstacle-web/blob/main/cpp/README.md) for CMake `FetchContent` integration.

## ROS 2 Package (`survey_obstacle_planner_ros`)

Standard ROS 2 `ament_python` wrapper package under [`ros2/survey_obstacle_planner_ros/`](https://github.com/flavves/survey-obstacle-web/tree/main/ros2/survey_obstacle_planner_ros) delegating to `survey-obstacle-planner`, publishing REP-103 ENU `nav_msgs/Path` and optional `mavros_msgs/WaypointList`:

```bash
pip install survey-obstacle-planner
colcon build --packages-select survey_obstacle_planner_ros
ros2 launch survey_obstacle_planner_ros planner.launch.py auto_optimize:=true frame_id:=map
```

See [`ros2/survey_obstacle_planner_ros/README.md`](https://github.com/flavves/survey-obstacle-web/blob/main/ros2/survey_obstacle_planner_ros/README.md) for topic definitions and launch parameters.

## Pure Rust Crate (`crates.io`)

100% safe Rust (`#![forbid(unsafe_code)]`) implementation under [`rust/`](https://github.com/flavves/survey-obstacle-web/tree/main/rust) powered by **`clipper2-rust`** (zero C/C++ FFI; compiles cleanly on Linux, macOS, Windows, ARM, and `wasm32`):

```bash
cargo add survey-obstacle-planner
```

```rust
use survey_obstacle_planner::{
    export_qgc_plan, optimize_mission, GeoPoint, MissionInput, Obstacle, OptimizeOptions, SurveyOptions,
};

let mission = MissionInput {
    survey_polygon: vec![
        GeoPoint::new(37.9512, 32.5648),
        GeoPoint::new(37.9514, 32.5675),
        GeoPoint::new(37.9498, 32.5677),
        GeoPoint::new(37.9496, 32.5650),
    ],
    obstacles: vec![Obstacle::circle(GeoPoint::new(37.9505, 32.5663), 18.0, "Tower")],
    options: SurveyOptions { spacing: 18.0, clearance: 2.0, ..SurveyOptions::default() },
    ..MissionInput::default()
};
let opt = optimize_mission(&mission, &OptimizeOptions::default());
let qgc_plan = export_qgc_plan(&opt.result, &mission);
```

See [`rust/README.md`](https://github.com/flavves/survey-obstacle-web/blob/main/rust/README.md) for full crate usage.

## Pure C# / .NET Library (`csharp/`)

100% pure managed C# (`.NET Standard 2.0`) implementation under [`csharp/`](https://github.com/flavves/survey-obstacle-web/tree/main/csharp) powered by **`Clipper2`** — zero native binaries, compatible with **Mission Planner** (.NET Framework 4.7.2/4.8), **Unity**, **MAUI**, **Avalonia/WPF**, and **.NET 6 / 8 / 9+**:

```bash
dotnet test csharp/tests/SurveyObstaclePlanner.Tests/SurveyObstaclePlanner.Tests.csproj -c Release
dotnet run --project csharp/examples/BasicSurvey/BasicSurvey.csproj -c Release
```

```csharp
using SurveyObstaclePlanner;

var mission = new MissionInput
{
    SurveyPolygon = { new GeoPoint(37.9512, 32.5648), new GeoPoint(37.9514, 32.5675), new GeoPoint(37.9498, 32.5677), new GeoPoint(37.9496, 32.5650) },
    Obstacles = { new CircleObstacle(new GeoPoint(37.9505, 32.5663), 18.0, "Tower") },
    Options = new SurveyOptions { Spacing = 18.0, Clearance = 2.0 },
};
OptimizationResult opt = SurveyPlanner.OptimizeSurvey(mission);
string qgcPlan = MissionExporter.ExportQgcPlan(opt.Result, mission);
```

See [`csharp/README.md`](https://github.com/flavves/survey-obstacle-web/blob/main/csharp/README.md) for [GitHub Releases `.nupkg`](https://github.com/flavves/survey-obstacle-web/releases) download and [GitHub Packages (NuGet)](https://github.com/flavves/survey-obstacle-web/packages) installation.

## Native iPhone App (`ios/`, iOS 17+ SwiftUI)

Offline-capable iPhone app under [`ios/`](https://github.com/flavves/survey-obstacle-web/tree/main/ios) built with **Swift 6**, **SwiftUI**, **MapKit**, and embedded **JavaScriptCore** running the shared v0.8.0 routing engine on-device — supporting `.survey.json` web project round-trips, KML polygon import, multi-field/corridor drawing, optimal angle & route comparison, camera GSD/overlap calculation, multi-battery splits, and QGC `.plan` / DJI Pilot 2 `.kmz` / KML / GeoJSON sharing:

```bash
cd ios
./scripts/test.sh        # SurveyCore Swift tests + JavaScriptCore engine bridge tests
./scripts/build.sh       # Linux xtool unsigned arm64 IPA (or ./scripts/xcode.sh on macOS)
```

See [`ios/README.md`](https://github.com/flavves/survey-obstacle-web/blob/main/ios/README.md) ([Türkçe](https://github.com/flavves/survey-obstacle-web/blob/main/ios/README.tr.md)) for Xcode, `xtool` USB device deployment, and TestFlight CI (`ios-release` environment) instructions.

## Web Application

Open the interactive planner directly in your browser at **[planner.batuhanokmen.com](https://planner.batuhanokmen.com/)** — no installation or backend required (desktop & mobile friendly):

- **Interactive Map Drawing, Search & GPS:** Draw a survey area polygon, add convex or concave polygon obstacles, place circular obstacles, and set a Home / RTL point. Search places or coordinates (decimal/DMS, offline-ready), jump to your live GPS location, drag obstacles directly to reposition them, drag corners to reshape, click edge midpoints to insert vertices, or right-click to delete them.
- **One-Click Optimal Route:** Click **Create Optimal Route** to automatically find the grid angle and entry corner that produce the shortest total flight distance around obstacles; modifying any parameter returns the mode to inactive until you click it again to re-optimize.
- **Camera Overlap (GSD) & Multi-Battery Split:** Calculate GSD, transect spacing, and trigger distance for Mavic 3E, Phantom 4 RTK, Matrice 30, Sony RX1R II, Sony A6000, or custom sensors; split long missions across multiple batteries with obstacle-avoiding swap legs and per-battery inspection/export.
- **Boundary Inset, Per-Corner Shrink/Expand & Click-to-Start:** Shrink the entire survey boundary inward uniformly, click any corner to adjust its individual shrink/expand offset, start the survey directly from that corner, or clear the start corner selection with one click.
- **Live Flight / Route Simulation:** Play back the full mission with an animated heading-aligned vehicle marker, color-coded flown trail (coverage vs. obstacle detour vs. approach/RTL), pulsing next-waypoint target ring, waypoint-by-waypoint stepping, timeline scrubbing, `1×–10×` speed control, and optional vehicle camera follow.
- **Real-Time Mission Controls:** Adjust grid angle, transect spacing, obstacle safety clearance, turnaround extension, flight altitude, entry corner, 90° cross-grid refly, alternate transects, Hover & Capture mode, and 2-Opt route shortening with instant visual feedback.
- **Import & Export:** Download KML 2.2 (`.kml`), QGroundControl (`.plan`), **DJI Pilot 2 WPML (`.kmz`)**, or GeoJSON (`.geojson`), and import existing `.kml` polygons directly onto the map.
- **Built-in Visual Guide & 6 Languages (`EN` · `TR` · `ES` · `FR` · `AZ` · `DE`):** Click **How to Use** in the top bar anytime for the step-by-step visual guide, switch between English, Turkish, Spanish, French, Azerbaijani, and German (help translate on [Crowdin](https://crowdin.com/project/survey-obstacle-planner) or see [`TRANSLATING.md`](https://github.com/flavves/survey-obstacle-web/blob/main/TRANSLATING.md)), and choose Satellite, OpenStreetMap, or Offline Dark Grid basemaps.

### Visual Walkthrough (How to Use)

#### 1. Interactive Survey Area & Obstacle Avoidance Overview
Draw a survey polygon, add polygon or circular obstacles, drag any obstacle body to move it in real time, and see coverage transects (yellow) and obstacle detours (cyan) update instantly.

![Interactive map overview with survey polygon, obstacles, and collision-free route](https://planner.batuhanokmen.com/assets/demos/demo-overview.png)

#### 2. One-Click Auto-Optimal Route (`Create Optimal Route`)
Click **Create Optimal Route** to find the grid angle and entry corner with the shortest total flight distance. Modifying any parameter drops the mode back to inactive; clicking again re-optimizes immediately.

![Animated demo of Create Optimal Route shortening flight distance and deactivating on manual edits](https://planner.batuhanokmen.com/assets/demos/demo-auto-optimize.gif)

#### 3. Boundary Inset, Per-Corner Resize & Clear Start Corner
Shrink the entire survey polygon inward uniformly, click any numbered corner to start directly from it and shrink/expand just that corner, or click **Clear Start / Clear Selection** to remove the start corner pin.

![Animated demo of boundary inset, per-corner shrink and expand, and clearing start corner](https://planner.batuhanokmen.com/assets/demos/demo-corner-controls.gif)

#### 4. Live Flight / Route Simulation
Press **Simulate** to trace the vehicle along Approach, Survey Coverage, Obstacle Detour, and Return (RTL) legs (`1×–10×` speed, waypoint stepping, and timeline scrubbing) before downloading your mission.

![Animated demo of live UAV flight simulation routing around U-shaped and circular obstacles](https://planner.batuhanokmen.com/assets/demos/demo-simulation.gif)

## Algorithm Overview & Benchmarks

Survey Obstacle Planner is the reference implementation of the **Ökmen Algorithm**. See [`ALGORITHM.md`](https://github.com/flavves/survey-obstacle-web/blob/main/ALGORITHM.md) for the mathematical model, pseudocode, limits, and related work. The browser engine (`planner.js`) and the Python library (`survey_obstacle_planner`) follow the same deterministic pipeline:

1. **WGS84 → Local NED Projection:** Converts geographic coordinates into an ellipsoidal local metric tangent plane.
2. **2D CSG Obstacle Expansion:** Expands polygon obstacles outward with miter joins (`clearance + 0.1 m`), approximates circular obstacles with grid-aligned circumscribed octagons (`8` sides), and unions overlapping obstacles into a single clean region (`ClipperLib` in JS, `Shapely` in Python).
3. **Boundary Inset & Per-Corner Offset:** Applies uniform inward inset or per-vertex normal-bisector shrink/expand with winding-number self-intersection protection.
4. **Parametric Clipping (`SurveyPathPlanner.clip`):** Clips coverage transects against `surveyArea \ obstacles` and turnaround extensions against `flightArea \ obstacles`, handling concave shapes, multiple obstacles, and collinear edges accurately.
5. **Visibility Graph + Dijkstra (`shortest_path`):** Lazily builds a visibility graph over the vertices of the free flight space and finds the guaranteed shortest collision-free detour between consecutive segments.
6. **Bounded 2-Opt Optimization (`optimize_order`):** Reorders clipped segments with cached visibility-graph costs and Euclidean lower-bound pruning to minimize repeated obstacle crossings while preserving coverage and entry/exit endpoints. With `free_endpoints` (`freeEndpoints` in JavaScript), it may also choose where the survey starts and ends, which shortens the route by a further 1.5% on average in our [benchmarks](https://github.com/flavves/survey-obstacle-web/blob/main/ALGORITHM.md#gain-from-a-free-start-and-end).
7. **Automatic Optimal Angle Search & Home/RTL Routing:** Evaluates geometry-aligned edge angles and a coarse-to-fine `1°` sweep to minimize total flight distance, and routes `Home → Entry` / `Exit → Home` through the same visibility planner.

| Benchmark Scenario | JS / TS (`npm`) | Python (`PyPI`) | Pure C++20 (`cpp/`) | Pure Rust (`rust/`) | Pure C# (`csharp/`) |
| --- | --- | --- | --- | --- | --- |
| 100×100 m + 80×20 m barrier (`s=10 m`, `c=2 m`, 2-Opt) | `1092.5 m` · `806.4 m` cov (**-24.3%**) | `1092.5 m` · `806.4 m` cov (**-24.3%**) | `1092.5 m` · `806.4 m` cov (**-24.3%**) | `1092.5 m` · `806.4 m` cov (**-24.3%**) | `1092.5 m` · `806.4 m` cov (**-24.3%**) |
| 250×180 m field + barn + 22 m tree + Home (`auto_optimize`) | `87°` · `3025.86 m` (**-241.5 m**) | `87°` · `3025.86 m` (**-241.5 m**) | `87°` · `3025.86 m` (**-241.5 m**) | `87°` · `3025.86 m` (**-241.5 m**) | `87°` · `3025.86 m` (**-241.5 m**) |

## Frequently Asked Questions

**How does QGroundControl `.plan` export preserve obstacle detours?**
Exported `.plan` files write explicit `SimpleItem` `MAV_CMD_NAV_WAYPOINT` (`16`) commands plus `MAV_CMD_DO_SET_CAM_TRIGG_DIST` (`206`) triggers and preserve all `geoFence` polygons/circles. This ensures QGroundControl, PX4, and ArduPilot execute the exact collision-free detour legs instead of regenerating straight transects.

**Can I import KML or GeoJSON polygons that contain holes?**
Yes. Both `load_kml` (`<innerBoundaryIs>`) and `load_geojson` (interior polygon rings) automatically treat polygon holes as exclusion obstacles, in addition to any separate obstacle polygons or circle features.

**Does it work completely offline without external GIS libraries?**
Yes. The browser app bundles Leaflet and ClipperLib locally with an offline coordinate grid basemap, and the Python package depends only on `shapely>=2.0` (no `pyproj`, GDAL, or network access required).

## Documentation & Citation

- **Algorithm definition:** See [`ALGORITHM.md`](https://github.com/flavves/survey-obstacle-web/blob/main/ALGORITHM.md) for the Ökmen Algorithm.
- **Academic citation:** See [`CITATION.cff`](https://github.com/flavves/survey-obstacle-web/blob/main/CITATION.cff) or use GitHub's **Cite this repository** button.
- **Release history:** See [`CHANGELOG.md`](https://github.com/flavves/survey-obstacle-web/blob/main/CHANGELOG.md).

## Local Development & Testing

```bash
# Serve web app locally & run JavaScript tests (Node.js 18+)
npm run serve
npm test

# Install Python package in editable mode & run Python + ROS 2 converter tests / linter
pip install -e ".[dev]"
pytest -v python/tests ros2/survey_obstacle_planner_ros/test
ruff check python ros2/survey_obstacle_planner_ros

# Build and test the Qt-free C++20 library
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release
cmake --build cpp/build -j
ctest --test-dir cpp/build --output-on-failure

# Build and test the pure safe Rust crate
cargo test --manifest-path rust/Cargo.toml

# Build and test the pure C# / .NET Standard 2.0 library
dotnet test csharp/tests/SurveyObstaclePlanner.Tests/SurveyObstaclePlanner.Tests.csproj -c Release
```

## Contributing & Community

Everyone is always welcome to support and contribute to **Survey Obstacle Planner** — bug reports, feature ideas, sample mission edge cases, translations, documentation, and Pull Requests of any size are greatly appreciated!

- **Open an Issue:** Choose a structured template ([Bug Report](https://github.com/flavves/survey-obstacle-web/issues/new?template=bug_report.yml), [Feature Request](https://github.com/flavves/survey-obstacle-web/issues/new?template=feature_request.yml), [Translation Request](https://github.com/flavves/survey-obstacle-web/issues/new?template=translation_request.yml), or [Question / Help](https://github.com/flavves/survey-obstacle-web/issues/new?template=question.yml)) on the [New Issue page](https://github.com/flavves/survey-obstacle-web/issues/new/choose).
- **Open a Pull Request:** Follow our global-standard workflow (fork, branch naming, local checks, JS/Python algorithm parity, and Conventional Commits) in [`CONTRIBUTING.md`](https://github.com/flavves/survey-obstacle-web/blob/main/CONTRIBUTING.md).
- **Translate the App:** Translate directly in your browser on [Crowdin](https://crowdin.com/project/survey-obstacle-planner), or submit a JSON PR — see [`TRANSLATING.md`](https://github.com/flavves/survey-obstacle-web/blob/main/TRANSLATING.md).
- **Support & Policies:** [`SUPPORT.md`](https://github.com/flavves/survey-obstacle-web/blob/main/SUPPORT.md) · [`CODE_OF_CONDUCT.md`](https://github.com/flavves/survey-obstacle-web/blob/main/CODE_OF_CONDUCT.md) · [`SECURITY.md`](https://github.com/flavves/survey-obstacle-web/blob/main/SECURITY.md).

## Third-Party Libraries

- [QGroundControl](https://github.com/mavlink/qgroundcontrol) — Apache-2.0 / GPL-3.0 dual license (base survey grid generation ported from `SurveyComplexItem`)
- [Shapely](https://shapely.readthedocs.io/) — BSD-3-Clause License (Python geometry backend)
- [Clipper2](https://github.com/AngusJohnson/Clipper2) — Boost Software License 1.0 (pure C++20 and C# geometry backend)
- [clipper2-rust](https://crates.io/crates/clipper2-rust) — Boost Software License 1.0 (pure safe Rust geometry backend)
- [Leaflet](https://leafletjs.com/) — BSD-2-Clause License (`vendor/leaflet.*`, web map)
- [clipper-lib](https://sourceforge.net/projects/jsclipper/) — Boost Software License 1.0 (`vendor/clipper.js`, browser/Node.js geometry backend)

## License

MIT — see [LICENSE](https://github.com/flavves/survey-obstacle-web/blob/main/LICENSE).

### Local web projects

Open **Projects on this device** to restore the latest ↻ autosave, keep snapshots with **Save copy**, or transfer an editable `.survey.json` file. Each edit replaces the automatic draft. Clearing browser storage deletes local IndexedDB records. Use Ctrl+Z and Ctrl+Y for undo and redo.

For offline browser regression tests, install Playwright and Chromium and run `node tests/browser.cjs` from the project root. Set `CHROME_BIN` to use another local Chromium executable.

### Photo coverage and mission checks (web and JavaScript)

Use `analyzeCoverage(result, options, camera)` for estimated coverage, missed square metres, shot rectangles and a north-first hit grid. Cells outside the adjusted target or inside buffered exclusions have value -1. The model assumes flat ground, nadir images, width across track and distance triggers starting at each survey entry, or the actual planned hover stops. Counts do not guarantee image overlap. The web app draws at most 500 outlines and computes the raster for up to 30,000 photos. A selected battery is evaluated against the whole target. **Reduce gaps** tries three spacing settings and applies an improvement if found.

`validateMission({surveyPolygon, obstacles, options, result})` checks basic coordinates, crossing edges, survey entry/exit and the 2D route against exclusions. Web export is blocked for errors. Terrain, vehicle dynamics, airspace and actual camera orientation remain outside the model. Review exported missions in the target software before flight.

### Multiple fields, corridors and route comparison (v0.8.0)

These new planning tools are available in the web app and the JavaScript/TypeScript package. Python, Rust, C++ and C# share the release number and retain their existing planning APIs.

- Draw separate parcels under **Multiple areas and corridors**. Travel between parcels may leave field boundaries, so mark all exclusions. Camera triggers are disabled on inter-field transit. Select the KML import option to treat unmarked outer polygons as survey areas. Otherwise only the first is a survey area. Inner rings remain exclusions.
- Set the full width, draw a centreline and finish to replace the current survey with an editable buffered strip. Home and obstacles are retained. The initial grid follows the longest segment and straight transects are clipped to the strip. Review coverage at bends.
- **Compare routes** evaluates the current angle and a 15° grid. It applies the distance-based coverage guard and compares candidates within one percentage point of the best sampled coverage. A heading change of at least 20° counts as a turn. The optional energy model applies cruise watts to the base time and turn watts to the added turn time. Turn overhead applies only to the comparison. Review battery limits after applying a row.

```js
import { buildCorridor, planSurvey, compareSurveyPlans } from 'survey-obstacle-planner';

const strip = buildCorridor([{lat: 39, lon: 32}, {lat: 39.003, lon: 32.002}], 60);
if (strip) {
  const input = { ...strip, options: { ...strip.options, spacing: 12, triggerDistance: 8 } };
  const result = planSurvey(input);
  if (result.ok) console.table(compareSurveyPlans(input, { preset: 'mavic3e' }));
}
```

For a multi-field mission, pass the primary polygon as `surveyPolygon` and the other rings as `options.additionalPolygons`. Reuse these options for validation and export.
