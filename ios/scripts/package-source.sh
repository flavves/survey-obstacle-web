#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
./scripts/prepare.sh
mkdir -p dist
zip -qr -FS dist/SurveyPlanner-iOS-Source.zip .gitignore README.md README.tr.md Package.swift Info.plist xtool.yml codemagic.yaml \
    Resources SimWrapper/App SimWrapper/Config SimWrapper/project.yml Sources Tests scripts \
    -x '*/.DS_Store' '*/__pycache__/*' 'SimWrapper/Config/Signing.generated.xcconfig'
