#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
./scripts/prepare.sh
export SURVEY_TEST_EXCHANGE="$(mktemp -d)"
trap 'rm -rf "$SURVEY_TEST_EXCHANGE"' EXIT
swift test
if [[ "$(uname)" = Linux ]] && /usr/bin/python3 -c '
import gi
for v in ("4.1", "4.0"):
    try:
        gi.require_version("JavaScriptCore", v)
        raise SystemExit(0)
    except ValueError:
        pass
raise SystemExit(1)
' 2>/dev/null; then
    /usr/bin/python3 scripts/test-engine.py "$SURVEY_TEST_EXCHANGE"
    swift test --filter MissionTests.testEngineExchange
else
    echo "JavaScriptCore GTK (4.0/4.1) yok. Motor entegrasyon testi atlandı."
fi
