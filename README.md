# Survey Obstacle Planner

**English** | [Türkçe](https://github.com/flavves/survey-obstacle-web/blob/main/README.tr.md)

Obstacle-avoiding UAV survey mission planner available both as a **standalone web application** ([Live Demo](https://flavves.github.io/survey-obstacle-web/)) and as a **Python library & CLI** (`survey-obstacle-planner`).

Create your survey boundary and exclusion obstacles in any standard GCS or GIS format (QGroundControl `.plan`, KML, GeoJSON, MAVLink WPL 110), run the obstacle-avoiding routing algorithm, and export the collision-free mission in the format your autopilot or mapping workflow expects.

## Supported Formats

| Format | Identifier(s) | Extension | Input | Output |
| --- | --- | --- | :---: | :---: |
| **QGroundControl Mission** | `plan`, `qgc` | `.plan` | Yes | Yes |
| **KML 2.2** (Google Earth / QGIS / DJI) | `kml` | `.kml` | Yes | Yes |
| **GeoJSON** (RFC 7946) | `geojson`, `json` | `.geojson` | Yes | Yes |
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

# Clear a pinned start corner or convert without re-routing around obstacles
survey-obstacle-planner route field.plan -o optimal.plan --clear-start-vertex --auto-optimize
survey-obstacle-planner convert field.plan -o preview.geojson --no-reroute
```

## Web Application

Open the interactive planner directly in your browser at **[flavves.github.io/survey-obstacle-web](https://flavves.github.io/survey-obstacle-web/)** — no installation or backend required:

- **Interactive Map Drawing & Editing:** Draw a survey area polygon, add convex or concave polygon obstacles, place circular obstacles, and set an optional Home / RTL point. Click and drag any obstacle directly to reposition it in real time, drag vertices to reshape, click edge midpoints to insert vertices, or right-click to remove them.
- **One-Click Optimal Route:** Click **Create Optimal Route** to automatically find the grid angle and entry corner that produce the shortest total flight distance around obstacles; modifying any parameter returns the mode to inactive until you click it again to re-optimize.
- **Boundary Inset, Per-Corner Shrink/Expand & Click-to-Start:** Shrink the entire survey boundary inward uniformly, click any corner to adjust its individual shrink/expand offset, start the survey directly from that corner, or clear the start corner selection with one click.
- **Live Flight / Route Simulation:** Play back the full mission with an animated heading-aligned vehicle marker, color-coded flown trail (coverage vs. obstacle detour vs. approach/RTL), pulsing next-waypoint target ring, waypoint-by-waypoint stepping, timeline scrubbing, `1×–10×` speed control, and optional vehicle camera follow.
- **Real-Time Mission Controls:** Adjust grid angle, transect spacing, obstacle safety clearance, turnaround extension, flight altitude, entry corner, 90° cross-grid refly, alternate transects, Hover & Capture mode, and 2-Opt route shortening with instant visual feedback.
- **Import & Export:** Download KML 2.2 (`.kml`), QGroundControl (`.plan`), or GeoJSON (`.geojson`), and import existing `.kml` polygons directly onto the map.
- **Bilingual Interface (`EN` / `TR`)** and **Multiple Basemaps** (Satellite, OpenStreetMap, Offline Dark Grid).

## Algorithm Overview

Both the browser engine (`planner.js`) and the Python library (`survey_obstacle_planner`) implement the exact same deterministic pipeline:

1. **WGS84 → Local NED Projection:** Converts geographic coordinates into a local metric tangent plane.
2. **2D CSG Obstacle Expansion:** Expands polygon obstacles outward with miter joins (`clearance + 0.1 m`), approximates circular obstacles with grid-aligned circumscribed octagons (`8` sides), and unions all overlapping obstacles into a single clean obstacle region (`ClipperLib` in JS, `Shapely` in Python).
3. **Boundary Inset & Per-Corner Offset:** Applies uniform inward inset or per-vertex normal-bisector shrink/expand with positive-winding self-intersection protection.
4. **Parametric Clipping (`SurveyPathPlanner.clip`):** Clips coverage transects against `surveyArea \ obstacles` and turnaround extensions against `flightArea \ obstacles`, handling concave shapes, multiple obstacles, and collinear edges accurately.
5. **Visibility Graph + Dijkstra (`shortest_path`):** Lazily builds a visibility graph over the vertices of the free flight space and finds the guaranteed shortest collision-free detour between consecutive segments.
6. **Bounded 2-Opt Optimization (`optimize_order`):** Reorders clipped segments with cached visibility-graph costs and Euclidean lower-bound pruning to minimize repeated obstacle crossings while preserving coverage and entry/exit endpoints.
7. **Approach & RTL Routing:** Uses the same visibility planner to route legs between the Home point and the survey entry/exit safely around nearby obstacles.

## Local Development & Testing

Serve the web app locally:

```bash
npm run serve
```

Run the JavaScript algorithm tests (Node.js 18+):

```bash
npm test
```

Run the Python library tests and linter:

```bash
pip install -e ".[dev]"
pytest -v
ruff check python
```

## Third-Party Libraries

- [Shapely](https://shapely.readthedocs.io/) — BSD-3-Clause License (Python geometry backend)
- [Leaflet](https://leafletjs.com/) — BSD-2-Clause License (`vendor/leaflet.*`, web map)
- [clipper-lib](https://sourceforge.net/projects/jsclipper/) — Boost Software License 1.0 (`vendor/clipper.js`, browser geometry backend)

## License

MIT — see [LICENSE](https://github.com/flavves/survey-obstacle-web/blob/main/LICENSE).
