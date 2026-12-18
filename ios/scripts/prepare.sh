#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
dest=Sources/SurveyPlanner/Resources/Engine
mkdir -p "$dest"
if [[ -f ../planner.js ]]; then
  cp ../planner.js ../vendor/clipper.js ../locales/bundle.js ../LICENSE "$dest/"
fi
for file in planner.js clipper.js bundle.js LICENSE; do
  test -s "$dest/$file" || { echo "Eksik dosya $dest/$file" >&2; exit 1; }
done
cp Resources/AppIcon.png SimWrapper/App/Assets.xcassets/AppIcon.appiconset/
