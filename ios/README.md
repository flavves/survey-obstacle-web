# Survey Obstacle Planner — iPhone App (`ios/`)

**English** | [Türkçe](README.tr.md)

Native **iOS 17+ (iPhone)** app built with **Swift 6**, **SwiftUI**, **MapKit**, optional **Core Location**, and embedded offline **JavaScriptCore** powered by the exact same v0.8.0 routing engine (`planner.js` + `ClipperLib`) used in the web planner.

- **Offline Route Planning:** Computes obstacle-avoiding survey grids, 2-Opt route shortening, optimal grid angles, multi-objective route comparisons, camera GSD/overlap footprints, and multi-battery splits completely on-device with zero backend.
- **Full `.survey.json` & KML Parity:** Opens and shares the same `survey-planner/1` `.survey.json` project files as the web app, imports KML polygons (including inner holes and multi-parcel roles), and exports **QGroundControl (`.plan`)**, **DJI Pilot 2 WPML (`.kmz`)**, **Google Earth (`.kml`)**, and **GeoJSON** via the iOS share sheet / Files app.
- **Privacy First:** Location permission is requested only when you explicitly tap the location button on the map.

## Building on Linux (`xtool`)

With Swift 6, [`xtool`](https://github.com/xtool-org/xtool), and the Darwin Swift SDK installed:

```bash
cd ios
./scripts/check-env.sh
./scripts/test.sh
./scripts/build.sh       # Unsigned arm64 IPA → ios/xtool/SurveyPlanner.ipa
./scripts/simulator.sh   # Apple Silicon Simulator .app zip → ios/dist/SurveyPlanner-Simulator-arm64.zip
```

To sign and install onto a USB-connected iPhone (requires `xtool auth login`):

```bash
cd ios
./scripts/device.sh
```

## Building on macOS (Xcode & XcodeGen)

```bash
cd ios
./scripts/xcode.sh
open SimWrapper/SurveyPhone.xcodeproj
```

Select the **SurveyPhone** scheme and an iPhone Simulator. For a physical device build, pick your own Apple Development team and bundle identifier under **Signing & Capabilities** (local builds default to `Automatic` signing via `SimWrapper/Config/Release.xcconfig`).

## Public Repo CI & TestFlight Secrets

Because this is a public open-source repository, iOS workflows follow strict least-privilege and cost-control rules:

- **Pull requests never build iOS:** Neither `.github/workflows/ios-release.yml` nor `.github/workflows/ios-test.yml` triggers on `pull_request`, so PRs never consume macOS minutes, never store large iOS artifacts, and never touch signing credentials.
- **Linux core tests only on `main`:** `.github/workflows/ios-test.yml` runs lightweight Linux-only `SurveyCore` unit tests and JavaScriptCore bridge tests when `ios/` or the shared JS engine changes on `main` (or via manual `workflow_dispatch`).
- **Manual / tag-only macOS builds:** `.github/workflows/ios-release.yml` runs only when:
  1. A maintainer clicks **Actions → iOS Build & TestFlight → Run workflow** (defaults to an **unsigned iOS Simulator build** with zero secrets and 14-day artifact retention), or
  2. A maintainer pushes an `ios-v*` tag (e.g. `git tag ios-v0.1.0 && git push origin ios-v0.1.0`) or runs `workflow_dispatch` with `upload_testflight=true`.

### Setting Up the `ios-release` GitHub Environment (Maintainers Only)

Never store Apple signing certificates or API keys in code or unprotected repo secrets. In GitHub:

1. Open **Settings → Environments → New environment** and create **`ios-release`**.
2. Under **Deployment branches and tags**, restrict deployments to **Selected branches and tags**: `main` and `ios-v*`. Optionally enable **Required reviewers** so every TestFlight upload requires explicit maintainer approval.
3. Add these **Environment secrets** inside **`ios-release`**:

| Secret Name | Description |
| --- | --- |
| `BUILD_CERTIFICATE_BASE64` | Base64-encoded Apple Distribution `.p12` certificate + private key (`base64 -w0 distribution.p12`) |
| `P12_PASSWORD` | Password protecting the `.p12` file |
| `BUILD_PROVISION_PROFILE_BASE64` | Base64-encoded **App Store Connect** `.mobileprovision` for `com.batuhanokmen.surveyplanner` |
| `KEYCHAIN_PASSWORD` | Random password for the temporary CI keychain (deleted after every run) |
| `APP_STORE_CONNECT_API_KEY_ID` | App Store Connect API Key ID (e.g. `AB12CD34EF`) |
| `APP_STORE_CONNECT_API_ISSUER_ID` | App Store Connect Issuer UUID |
| `APP_STORE_CONNECT_API_KEY_BASE64` | Base64-encoded `AuthKey_<ID>.p8` private key |

## Project Layout

- `Sources/SurveyCore` — Platform-independent mission schema, validation, KML parser, route models, and undo/redo history (tested on Linux & macOS).
- `Sources/SurveyPlanner` — SwiftUI screens, MapKit canvas, Core Location handler, local autosave, Files import/export, and `JavaScriptCore` engine actor (`Resources/Bridge.js`).
- `SimWrapper` — XcodeGen wrapper (`project.yml`, `Config/Release.xcconfig`, asset catalog) for Xcode & TestFlight archives.
- `scripts/prepare.sh` — Copies `planner.js`, `vendor/clipper.js`, `locales/bundle.js`, and `LICENSE` from the repository root into the app bundle resources (gitignored copies, always synced on build).

> **Note:** Route and coverage estimates assume flat terrain and a nadir camera. Terrain elevation, airspace, and vehicle dynamics are not verified — always inspect exported flight plans in your GCS/autopilot software before flying.
