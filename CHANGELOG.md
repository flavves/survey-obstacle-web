# Changelog

All notable changes to **Survey Obstacle Planner** are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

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
