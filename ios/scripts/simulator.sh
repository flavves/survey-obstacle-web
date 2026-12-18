#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export PATH="$HOME/.local/bin:$PATH"
./scripts/prepare.sh
xtool dev build --configuration release --triple arm64-apple-ios-simulator </dev/null
mkdir -p dist
(cd xtool && zip -qr -FS ../dist/SurveyPlanner-Simulator-arm64.zip SurveyPlanner.app)
test -s dist/SurveyPlanner-Simulator-arm64.zip
echo "Simülatör paketi hazır: $(pwd)/dist/SurveyPlanner-Simulator-arm64.zip"
