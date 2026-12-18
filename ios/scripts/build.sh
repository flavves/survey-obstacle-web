#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export PATH="$HOME/.local/bin:$PATH"
./scripts/prepare.sh
xtool dev build --configuration release --ipa "$@" </dev/null
test -s xtool/SurveyPlanner.ipa
echo "IPA hazır: $(pwd)/xtool/SurveyPlanner.ipa"
