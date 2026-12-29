# Changelog

All notable changes to **Survey Obstacle Planner** are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.9.1] - 2026-12-29

### Fixed

- **Safety: battery legs could cross an obstacle** ([#1](https://github.com/flavves/survey-obstacle-web/issues/1)). The battery splitter modelled circles without the grid angle, so a survey line could end inside its buffer. It then connected that line to Home with a straight leg through the obstacle. The splitter now uses the same buffers as the planner. If a battery has no safe path to or from Home, the split fails with `ok: false`. In JavaScript, a clearance of 0 is no longer treated as 2 m.
- **Safety: an obstacle in the notch of a concave field was ignored** ([#2](https://github.com/flavves/survey-obstacle-web/issues/2)). Survey lines cross such a notch by default, but avoidance only ran for obstacles that touch the survey area. It now also runs when the route itself crosses an obstacle.
- The optimizer returned a rounded grid angle when the requested settings were already the best. Its options now reproduce its route.

All versions are affected: JavaScript, Python, C++, Rust, C#, ROS 2 and the web planner. **If you split a mission by battery around obstacles, or have obstacles in a notch of a concave field, update and plan the mission again.**

## [0.9.0] - 2026-12-25

### Fixed

- **Safety: C++, Rust and C# routes could cross an obstacle.** The tolerance for points on a border was smaller than the integer grid of the geometry library, so points on a border were classified unreliably. In a test on 600 synthetic fields, 30 of 525 C++ routes, 30 of 544 Rust routes and 36 of 528 C# routes crossed an obstacle. Another 10 or 11 kept less than the requested clearance, and some fields got a longer route than needed or none. With the fix each version returns 566 routes and all of them keep the clearance. **If you use version 0.8.2 or older of these three packages, update and plan your missions again.** The same check found no such route from the JavaScript and Python versions, which the web planner and the ROS 2 package use.
- C++, Rust and C# now plan the same routes as JavaScript. Every language is tested against the shared cases in `tests/parity/`.
- Correct the published comparison with Fields2Cover: it completed all 87 fields that it was given with a free line angle, not 95.6%. Four fields that it never received had been counted as incomplete.

### Added

- Option `freeEndpoints` (`free_endpoints` in Python, C++, Rust and ROS 2, `FreeEndpoints` in C#, `--free-endpoints` on the command line, a checkbox in the web planner). The reordering may then choose the first and last survey line. Routes are 1.5% shorter on average on the benchmark fields. It is off by default.
- Compare the Ökmen Algorithm with the planner of Bähnemann et al. in `benchmarks/polygon_coverage/`.
- Add reproducible benchmarks for the Ökmen Algorithm in `benchmarks/`, with ordering baselines, an exact solver for small fields and independent route checks. Run them with `npm run bench`.
- Report the measured results in `ALGORITHM.md`.
- Compare the Ökmen Algorithm with Fields2Cover 2.1.0 on the same fields in `benchmarks/fields2cover/`, and report where each one is better.

## [0.8.2] - 2026-12-25

- docs: name the planning engine the Ökmen Algorithm (in full, the Ökmen Survey Planning Algorithm). Package names and APIs are unchanged.
- Add `ALGORITHM.md` with the mathematical model, pseudocode, limits, related work, and citation.
- Correct source comments that credited the obstacle planner to QGroundControl, and credit QGroundControl for the base survey grid.

## [0.8.0] - 2026-12-18

- feat: plan multiple fields and corridors and compare route objectives
- Draw and edit separate survey areas. Keep camera triggers off during inter-field transit and preserve area roles in KML.
- Create buffered strips from a centreline. Compare sampled angles by distance, time, turns, coverage, balance and optional power estimates.
- New planning features are available in the web app and JavaScript/TypeScript package.

## [0.7.0] - 2026-12-18

- feat: map estimated photo coverage and validate 2D missions
- Inspect per-shot footprints, estimate gaps and try tighter spacing in the web planner.
- Expose analyzeCoverage and validateMission in JavaScript and TypeScript. Block invalid web exports.

## [0.6.0] - 2026-12-18

- feat: save and restore local projects with undo and redo
- Transfer editable JSON, keep named snapshots and restore the last IndexedDB draft.
- Resize the mobile sheet and declutter waypoint labels at low zoom.

## [0.5.2] - 2026-12-18

- fix: preserve survey coverage and reject over-budget battery splits
- Keep KML exclusions and reset stale Home on web import. Restore overlap defaults and camera links.
- Download one QGC plan per battery as a ZIP in the web app and Python route CLI.

## [0.5.0] - 2026-12-17

### Added
- **Pure Safe Rust Crate (`rust/` — `survey-obstacle-planner`):** 100% safe Rust (`#![forbid(unsafe_code)]`) port backed by `clipper2-rust` (zero C/C++ FFI; Linux/macOS/Windows/ARM/`wasm32` compatible) with exact deterministic parity across all routing, optimization, coverage guard, camera GSD, multi-battery split, simulation track, and KML/GeoJSON/QGC `.plan`/WPL 110 exporters.
- **Pure C# / .NET Standard 2.0 Library (`csharp/` — `SurveyObstaclePlanner`):** 100% pure managed C# library backed by `Clipper2` NuGet (zero native DLLs; Mission Planner `.NET Framework 4.7.2+`, Unity, MAUI, and `.NET 6/8/9+` compatible) with xUnit parity tests and NuGet packaging metadata.
- **README & Release Automation:** Added live `npm` version badges to `README.md` and `README.tr.md`, added Rust & C# CI test jobs in `test.yml`, synced `rust/Cargo.toml` and `SurveyObstaclePlanner.csproj` in `scripts/auto_version.py`, and added optional `crates.io` (`CARGO_REGISTRY_TOKEN`) and `NuGet.org` (`NUGET_API_KEY`) publish jobs.

## [0.4.0] - 2026-12-17

### Added
- **JavaScript / TypeScript `npm` Package (`survey-obstacle-planner`):** Dual CommonJS (`index.cjs`) and native ESM (`index.mjs`) entrypoints with automatic `ClipperLib` & locale initialization, complete TypeScript declarations (`index.d.ts`), clean `files` tarball whitelist, automated `npm` package tests (`tests/npm-package.test.mjs`), and optional CI publish job (`NPM_TOKEN`).
- **Pure C++20 Qt-Free Library (`cpp/`):** Standalone CMake library (`survey_obstacle_planner::survey_obstacle_planner`) backed by **Clipper2** (zero Qt dependencies) with full algorithmic parity against JavaScript & Python (WGS84 ↔ Local NED, obstacle expansion, Visibility Graph + Dijkstra, bounded 2-Opt, uniform/per-vertex boundary offset with bowtie protection, auto-optimal angle search with 95% coverage guard, camera GSD calculator, multi-battery split, simulation track, and zero-dependency KML / GeoJSON / QGC `.plan` / MAVLink WPL 110 exporters).
- **ROS 2 Package (`ros2/survey_obstacle_planner_ros/`):** Standard `ament_python` wrapper node (`planner_node`) and launch file (`planner.launch.py`) delegating to `survey-obstacle-planner`, with pure-Python REP-103 ENU `nav_msgs/Path` and optional `mavros_msgs/WaypointList` converters tested in CI.

## [0.3.1] - 2026-12-17

### Fixed
- **Full-Mission Distance & Time Parity (`planSurvey` ↔ `buildSimulationTrack`):** Included outer `Home → Entry` and `Exit → Home` transition legs in `stats.totalDistance`, `stats.transitDistance`, `stats.transitionDistance`, and `stats.estimatedTimeSeconds` across both JS and Python so sidebar metrics, simulation telemetry, and optimal-angle scoring measure the exact same flight path (eliminating the ~90 m display discrepancy and Home-return angle bias).
- **Optimal Route Coverage Completeness Guard (`minCoverageRatio`):** Added a 95% coverage completeness floor (relative to `min(peakCoverage, effectiveArea / spacing)`) to `findOptimalSurveyPlan` and `optimize_survey` so angles that appear shorter solely by dropping survey coverage are never selected over full-coverage routes.

## [0.3.0] - 2026-12-17

### Added
- **DJI Pilot 2 `.kmz` (WPML 1.0.2) Export:** Native zero-dependency PKZIP archive writer in browser JS (`exportToDJIKMZ`) and Python (`export_dji_kmz` / `route_mission(..., output_path="mission.kmz")` / CLI `--to kmz --dji-drone`) generating `wpmz/template.kml` and `wpmz/waylines.wpml` with nadir `-90°` gimbal control, `multipleDistance` / `reachPoint` camera actions strictly on coverage legs, selectable DJI aircraft profiles (M3E, M3T, M3M, M30/30T, M300/350 P1), and multi-wayline battery support.
- **Camera Overlap & GSD Calculator:** Built-in photogrammetry presets (`mavic3e`, `p4rtk`, `matrice30`, `sony_rx1r2`, `sony_a6000`) plus custom sensor support (`computeCameraFootprint` / `compute_camera_footprint` / CLI `--camera --front-overlap --side-overlap`) that compute GSD (cm/px), transect spacing, and trigger distance from altitude and overlap percentages.
- **Multi-Battery Mission Splitting:** Deterministic battery splitter (`splitMissionByBattery` / `split_mission_by_battery` / `RoutedMission.split_by_battery` / CLI `--max-flight-time --battery-reserve`) that partitions long missions using obstacle-avoiding swap return and resume legs, with per-battery map colors, filtering chips, simulation, and export.
- **Place & Coordinate Search + My Location:** Compact toolbar popover supporting offline decimal/DMS coordinates, OpenStreetMap Nominatim place search, and browser GPS geolocation (`My Location`).
- **Mobile-Responsive Map-First UI:** Redesigned narrow-screen layout with swipeable single-row top toolbar, top-right zoom clearance, compact simulation pill, iOS safe-area insets, and collapsible bottom control sheet.
- **Custom Domain & Automated Release CI:** Migrated live web app to `https://planner.batuhanokmen.com/` with Crowdin GitHub Action localization sync and automated semantic versioning/PyPI release pipeline.

## [0.2.0] - 2026-12-17

### Added
- **6-Language Internationalization (`en`, `tr`, `es`, `fr`, `az`, `de`):** Full English, Turkish, Spanish, French, Azerbaijani, and German translations across the web app, visual How-to-Use guide, JavaScript planner, Python library, and CLI (`--lang`).
- **Community Translation Infrastructure:** Standard JSON locale files (`locales/*.json`), `crowdin.yml` (Crowdin), `.weblate` (Hosted Weblate), [`TRANSLATING.md`](TRANSLATING.md), `scripts/sync-locales.mjs`, and automated placeholder/key parity CI tests.
- **Visual Walkthrough & In-App Guide:** Real satellite-imagery demo screenshots & animated GIFs (`assets/demos/`) plus a native `<dialog>` visual **How to Use** guide inside the web app.
- **Open-Source Community & Contribution Standards:** Added `CONTRIBUTING.md`, `CODE_OF_CONDUCT.md`, `SECURITY.md`, `SUPPORT.md`, structured GitHub Issue Forms (`.github/ISSUE_TEMPLATE/`), and `.github/PULL_REQUEST_TEMPLATE.md`.

### Fixed
- Hidden SVG icon specificity in the simulation play/pause button and timeline scrubber initialization when scrubbing prior to playback.

## [0.1.1] - 2026-12-17

### Added
- SEO and AI-engine discovery assets: Schema.org JSON-LD (`WebApplication`, `SoftwareSourceCode`, `FAQPage`), Open Graph & Twitter Card metadata (`og-preview.png`), `robots.txt`, `sitemap.xml`, `site.webmanifest`, `llms.txt`, `llms-full.txt`, and `CITATION.cff`.
- Expanded PyPI package metadata, classifiers, project URLs, benchmarks, and FAQ documentation.

## [0.1.0] - 2026-12-17

### Added
- **Python Library & CLI (`survey-obstacle-planner`):** Full deterministic Python port using `shapely>=2.0` with zero `pyproj`/Qt dependency, PEP 561 typing (`py.typed`), and CLI (`route` & `convert` commands).
- **Multi-Format Mission I/O & Conversion:** Load QGroundControl `.plan` (Survey ComplexItem + GeoFence polygons/circles + Home/RTL), KML 2.2 (including `<innerBoundaryIs>` holes), GeoJSON (including polygon holes), and MAVLink `QGC WPL 110`; export to `.plan`, `.kml`, `.geojson`, `.waypoints` (`QGC WPL 110`), `.gpx`, and `.csv`.
- **Automatic Optimal Route Finder:** `findOptimalSurveyPlan` (JS) and `optimize_survey` / `auto_optimize=True` (Python) + **Create Optimal Route** UI toggle button that finds the grid angle and entry corner minimizing total flight distance (auto-deactivates on manual edits and re-optimizes on click).
- **Boundary Inset, Per-Corner Shrink/Expand & Start Corner Controls:** Uniform inward boundary shrinking, per-corner normal-bisector shrink/expand with self-intersection protection, click-to-start polygon corner, and one-click **Clear Start Corner** (`clear_start_vertex()`).
- **Standalone Browser App:** Interactive Leaflet drawing, obstacle drag-to-move, live flight/drive simulation HUD, and English/Turkish (`EN`/`TR`) interface.
