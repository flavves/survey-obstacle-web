#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export PATH="$HOME/.local/bin:$PATH"
./scripts/prepare.sh
xtool dev run --configuration release --usb "$@" </dev/null
