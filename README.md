# Survey Obstacle Planner

**English** | [Türkçe](README.tr.md)

A standalone, browser-based UAV survey mission planner that automatically routes grid transects around polygon and circular exclusion obstacles — no installation, backend server, or desktop GCS required.

## Features

- **Interactive Map Drawing & Editing:** Draw a survey area polygon, add convex or concave polygon obstacles, place circular obstacles, and set an optional Home / RTL point. Click and drag any obstacle directly to reposition it in real time, drag vertices to reshape, click edge midpoints to insert vertices, or right-click to remove them.
- **Live Flight / Route Simulation:** Play back the full mission with an animated heading-aligned vehicle marker, color-coded flown trail (coverage vs. obstacle detour vs. approach/RTL), pulsing next-waypoint target ring, waypoint-by-waypoint stepping, timeline scrubbing, `1×–10×` speed control, and optional vehicle camera follow.
- **Real-Time Mission Controls:** Adjust grid angle, transect spacing, obstacle safety clearance, inward survey boundary inset (uniform or per-corner shrink/expand), turnaround extension, flight altitude, entry corner (or click any polygon corner to start directly from it), 90° cross-grid refly, alternate transects, Hover & Capture mode, and 2-Opt route shortening with instant visual feedback.
- **Import & Export:**
  - **KML 2.2 (`.kml`):** Exports the complete flight path, active coverage transects, obstacle detour legs, numbered waypoints, survey boundary, and exclusion obstacles in organized folders (compatible with Google Earth, QGIS, DJI Pilot, and GCS tools).
  - **QGroundControl (`.plan`):** Exports MAVLink navigation waypoints, camera trigger commands, and GeoFence obstacles.
  - **GeoJSON (`.geojson`)** and **KML Polygon Import** (load an existing `.kml` boundary directly onto the map).
- **Bilingual Interface (`EN` / `TR`):** Instant language switching in the top bar, persisted automatically in browser storage.
- **Basemap Options:** Switch between Satellite imagery (Esri World Imagery), Street map (OpenStreetMap), and an offline dark coordinate grid.

## How to Use

1. **Define the Survey Area:** Start from one of the built-in presets, import an existing `.kml` polygon, or click **Survey Area** in the toolbar to draw your own boundary on the map.
2. **Place Obstacles:** Use **Polygon Obstacle** or **Circle Obstacle** to mark no-fly structures, trees, towers, or terrain hazards. Optionally place a **Home** pin to route takeoff and return legs around obstacles as well.
3. **Tune Parameters:** Set grid angle, transect spacing, clearance buffer (default `2.0 m`), turnaround distance, flight altitude, and entry corner in the side panel.
4. **Download the Route:** Enter a mission name and click **Download KML (`.kml`)**, **QGC `.plan`**, or **GeoJSON**.

## Algorithm Overview

All geometry and routing runs client-side in `planner.js`:

1. **WGS84 → Local NED Projection:** Converts geographic coordinates into a local metric tangent plane.
2. **2D CSG Obstacle Expansion (`ClipperLib`):** Expands polygon obstacles outward with miter joins (`clearance + 0.1 m`), approximates circular obstacles with grid-aligned circumscribed octagons (`8` sides), and unions all overlapping obstacles into a single clean obstacle region.
3. **Parametric Clipping (`SurveyPathPlanner.clip`):** Clips coverage transects against `surveyArea \ obstacles` and turnaround extensions against `flightArea \ obstacles`, handling concave shapes, multiple obstacles, and collinear edges accurately.
4. **Visibility Graph + Dijkstra (`shortestPath`):** Lazily builds a visibility graph over the vertices of the free flight space and finds the guaranteed shortest collision-free detour between consecutive segments.
5. **Bounded 2-Opt Optimization (`optimizeOrder`):** Reorders clipped segments with cached visibility-graph costs and Euclidean lower-bound pruning to minimize repeated obstacle crossings while preserving coverage and entry/exit endpoints.
6. **Approach & RTL Routing:** Uses the same visibility planner to route legs between the Home point and the survey entry/exit safely around nearby obstacles.

## Running Locally & Testing

No build step is needed — open `index.html` directly in a modern browser or serve the folder locally:

```bash
npm run serve
```

Run the automated algorithm test suite (Node.js 18+):

```bash
npm test
```

## Third-Party Libraries

- [Leaflet](https://leafletjs.com/) — BSD-2-Clause License (`vendor/leaflet.*`)
- [clipper-lib](https://sourceforge.net/projects/jsclipper/) — Boost Software License 1.0 (`vendor/clipper.js`)

## License

MIT — see [LICENSE](LICENSE).
