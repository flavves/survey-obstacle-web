#!/usr/bin/env bash
set -u -o pipefail
cd "$(dirname "$0")/.."
export PATH="$HOME/.local/bin:$PATH"

ok() { printf "  [TAMAM]  %s\n" "$1"; }
warn() { printf "  [UYARI]  %s\n" "$1"; }
missing() { printf "  [EKSİK]  %s\n" "$1"; MISSING=$((MISSING + 1)); }
MISSING=0

echo "Survey Planner (iOS) — ortam kontrolü"
echo "Proje: $(pwd)"
echo
if command -v swift >/dev/null 2>&1; then ok "$(swift --version 2>/dev/null | head -n1)"; else missing "swift yok"; fi
if command -v xtool >/dev/null 2>&1; then ok "$(xtool --version 2>/dev/null | head -n1)"; else missing "xtool yok"; fi
if command -v xtool >/dev/null 2>&1; then
    SDK="$(xtool sdk status 2>&1 || true)"
    if [[ "${SDK}" == *"Darwin SDK is installed"* ]]; then ok "Darwin SDK kurulu"; else missing "Darwin SDK kurulu değil"; fi
    AUTH="$(xtool auth status 2>&1 || true)"
    if [[ "${AUTH}" == *"Logged in"* ]]; then ok "Apple oturumu açık"; else warn "Apple oturumu kapalı (imzasız derleme çalışır)"; fi
fi
if (( MISSING > 0 )); then exit 2; fi
echo "Sonuç: ortam hazır."
