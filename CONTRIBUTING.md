# Contributing to Survey Obstacle Planner

Thank you for your interest in contributing to **Survey Obstacle Planner**!

Everyone is always welcome to support and contribute to this project — whether you are reporting a bug, requesting a feature, adding a new language, sharing tricky survey geometry edge cases, improving documentation, or submitting code. No contribution is too small.

By participating in this project, you agree to abide by our [Code of Conduct](CODE_OF_CONDUCT.md).

---

## Ways to Contribute

- **Report a bug:** Found a routing edge case, format conversion issue, or UI glitch? Open a [Bug Report](https://github.com/flavves/survey-obstacle-web/issues/new?template=bug_report.yml).
- **Suggest a feature or format:** Have an idea for a new autopilot/GIS format, algorithm improvement, or web workflow? Open a [Feature Request](https://github.com/flavves/survey-obstacle-web/issues/new?template=feature_request.yml).
- **Translate the interface:** Help add or improve languages in your browser on [Crowdin](https://crowdin.com/project/survey-obstacle-planner) or via JSON PR — see [TRANSLATING.md](TRANSLATING.md).
- **Submit code & tests:** Fix bugs, implement enhancements, or improve JS/Python test coverage via a Pull Request.
- **Improve documentation & examples:** Clarify guides, add real-world Python/CLI snippets, or expand FAQs.
- **Help other users:** Answer questions, verify bug reproductions, or share sample mission layouts.

Looking for a place to start? Browse issues labeled [`good first issue`](https://github.com/flavves/survey-obstacle-web/labels/good%20first%20issue) or [`help wanted`](https://github.com/flavves/survey-obstacle-web/labels/help%20wanted).

---

## How to Open an Issue

1. **Search existing issues first** at [GitHub Issues](https://github.com/flavves/survey-obstacle-web/issues) (open and closed) to check whether your topic has already been reported or discussed.
2. **Choose the right template** from the [New Issue chooser](https://github.com/flavves/survey-obstacle-web/issues/new/choose):
   - **Bug Report** — unexpected routing output, import/export errors, CLI failures, or web UI bugs.
   - **Feature Request** — new capabilities, format support, algorithm improvements, or UI enhancements.
   - **Translation / Language Request** — request a new language or flag translation issues.
   - **Question / Help** — workflow guidance, API usage questions, or integration help.
3. **Provide clear, reproducible details:**
   - Specify the affected component (Web App, Python Library, CLI, Format Converter, or Translations).
   - For routing or format bugs, include minimal sample coordinates or an anonymized `.plan` / `.kml` / `.geojson` / `.waypoints` snippet along with the planner parameters (`grid_angle`, `spacing`, `clearance`, `boundary_inset`, etc.).
   - Include your browser + OS (for web issues) or Python + `survey-obstacle-planner` + `shapely` version (for Python/CLI issues).
4. **Security issues:** Do **not** report security vulnerabilities in public issues. Please follow [SECURITY.md](SECURITY.md).

---

## How to Open a Pull Request

We follow standard GitHub Fork & Pull Request practices.

### 1. Discuss Large Changes First

- Small bug fixes, test additions, typo fixes, documentation updates, and translations can go straight to a Pull Request.
- For larger architectural changes, new public API methods, or new mission formats, please open an issue first so we can align on the design before you invest time implementing it.

### 2. Fork, Clone & Create a Branch

```bash
# 1. Fork the repository on GitHub, then clone your fork
git clone https://github.com/<your-username>/survey-obstacle-web.git
cd survey-obstacle-web

# 2. Add the upstream remote to stay up to date
git remote add upstream https://github.com/flavves/survey-obstacle-web.git
git fetch upstream

# 3. Create a descriptive branch from upstream/main
git checkout -b feat/your-feature-name upstream/main
```

Recommended branch prefixes: `feat/`, `fix/`, `docs/`, `i18n/`, `test/`, `refactor/`, `ci/`.

### 3. Set Up Your Local Development Environment

#### Web App & JavaScript Planner (Node.js 18+)

The web application is completely static (zero build step, zero backend):

```bash
# Run JavaScript planner & i18n unit tests
npm test

# Serve the web app locally at http://localhost:8080
npm run serve
```

#### Python Library & CLI (Python 3.9+)

```bash
# Create and activate a virtual environment
python3 -m venv .venv
source .venv/bin/activate   # Windows: .venv\Scripts\activate

# Install in editable mode with test, lint, and build tools
pip install -e ".[dev]"

# Run tests, linter, and package build check
pytest -v
ruff check python
python -m build
```

### 4. Repository Structure & Engineering Guidelines

| Path | Responsibility |
| --- | --- |
| `planner.js` | Deterministic JavaScript routing engine (ClipperLib CSG, Visibility Graph, Dijkstra, 2-Opt, Auto-Angle) |
| `index.cjs`, `index.mjs`, `index.d.ts` | Dual CJS/ESM `npm` package entrypoints and TypeScript type definitions |
| `app.js`, `index.html`, `styles.css` | Static Leaflet web interface, drawing tools, simulation HUD, and visual How-to-Use dialog |
| `locales/` & `scripts/sync-locales.mjs` | Source JSON translation files (`locales/*.json`) and bundle sync script |
| `python/survey_obstacle_planner/` | Typed Python library (`planner.py`, `formats.py`, `geo.py`, `models.py`, `cli.py`, `i18n.py`) |
| `cpp/` | Pure C++20 Qt-free CMake library backed by Clipper2 (`include/`, `src/`, `tests/`, `examples/`) |
| `rust/` | Pure safe Rust crate (`#![forbid(unsafe_code)]`) backed by `clipper2-rust` |
| `csharp/` | Pure managed C# (`.NET Standard 2.0`) library backed by `Clipper2` (`src/`, `tests/`, `examples/`) |
| `ros2/survey_obstacle_planner_ros/` | ROS 2 `ament_python` wrapper node, launch file, and ENU/MAVROS converters |
| `tests/` | Node.js test suite (`planner.test.js`, `i18n.test.js`, `npm-package.test.mjs`) |
| `python/tests/` | Pytest suite (`test_planner.py`, `test_formats.py`) |

Please keep these core principles in mind:

- **Cross-Language Algorithm Parity:** Changes to the core routing algorithm (`planner.js`, `python/survey_obstacle_planner/planner.py`, `cpp/src/planner.cpp`, `rust/src/planner.rs`, and `csharp/src/SurveyObstaclePlanner/SurveyPlanner.cs`) should preserve deterministic parity across all engines and include matching unit tests.
- **Minimal Dependencies & Offline-First:** Keep the browser app static with no backend requirement, and keep the Python package runtime dependency limited to `shapely>=2.0` unless explicitly approved in an issue.
- **Translations:** Edit only `locales/*.json` (and `locales/languages.json` when adding a language), then run `npm run sync-locales` to regenerate `locales/bundle.js` and `python/survey_obstacle_planner/locales.json`. Never hand-edit generated bundles. See [TRANSLATING.md](TRANSLATING.md).
- **Code Style & Typing:**
  - Python code must pass `ruff check python` (`line-length = 110`, Python `>=3.9` compatibility, rules `E, F, I, UP, B, SIM, RUF`) and maintain accurate type annotations (`py.typed`).
  - JavaScript, HTML, and CSS should remain readable, modular, accessible, and consistent with the surrounding codebase.
- **Focused Scope:** Keep each Pull Request focused on a single concern. Avoid mixing unrelated refactors or formatting churn with feature or bug-fix changes.

### 5. Commit Message Convention

We follow [Conventional Commits](https://www.conventionalcommits.org/):

```text
<type>(<optional-scope>): <short imperative summary>
```

| Type | When to use | Example |
| --- | --- | --- |
| `feat` | New feature or capability | `feat(formats): add Litchi CSV mission export` |
| `fix` | Bug fix | `fix(planner): handle collinear obstacle edges during clipping` |
| `perf` | Performance improvement | `perf(planner): cache visibility edges across angle sweep` |
| `docs` | Documentation only | `docs(readme): add ArduPilot QGC .plan example` |
| `i18n` | Translations / localization | `i18n(locales): add Portuguese translation` |
| `test` | Adding or updating tests | `test(formats): cover KML polygon holes with multiple rings` |
| `refactor` | Code restructuring without behavior change | `refactor(geo): simplify NED tangent projection helper` |
| `ci` / `chore` | CI workflows, tooling, maintenance | `ci(test): add Python 3.14 matrix target` |

Write commit messages in English so release notes and repository history stay consistent for all contributors.

### 6. Run All Checks Before Opening Your PR

Match what GitHub Actions CI runs (`.github/workflows/test.yml`):

```bash
# If you touched anything under locales/:
npm run sync-locales

# JavaScript & i18n tests
npm test

# Python lint & test suite
ruff check python
pytest -v
```

### 7. Submit the Pull Request

1. Push your branch to your fork:
   ```bash
   git push -u origin feat/your-feature-name
   ```
2. Open a Pull Request against `flavves/survey-obstacle-web` (`main` branch).
3. Fill out every applicable section of the Pull Request template, link related issues (e.g., `Fixes #42`), and attach before/after screenshots or a short GIF for any UI change.
4. Wait for CI checks (`JavaScript Planner Tests` and `Python Tests & Build`) to pass.
5. Respond to review feedback cleanly; once approved and green, a maintainer will merge your PR.

---

## License

By contributing to **Survey Obstacle Planner**, you agree that your contributions will be licensed under the repository's [MIT License](LICENSE).
