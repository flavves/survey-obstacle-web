#!/usr/bin/env bash
# Validates Apple signing files in an out-of-repo directory and uploads them
# to the protected GitHub Environment (`ios-release`) for TestFlight builds.
#
# Usage:
#   ./scripts/testflight-secrets.sh hazirla <folder>   Validate & write <folder>/github-secrets.txt
#   ./scripts/testflight-secrets.sh yukle   <folder>   Validate & upload via `gh secret set --env ios-release`
#
# Expected files in <folder> (outside any git repo, e.g. ~/survey-imza):
#   - distribution.cer + dagitim.key   (or existing dagitim.p12)
#   - App Store Connect *.mobileprovision for com.batuhanokmen.surveyplanner
#   - AuthKey_XXXXXXXXXX.p8
set -euo pipefail

REPO="${REPO:-flavves/survey-obstacle-web}"
ENVIRONMENT="${ENVIRONMENT:-ios-release}"
BUNDLE_ID="com.batuhanokmen.surveyplanner"
mode="${1:-}"
dir="${2:-}"

if [[ -z "$mode" || -z "$dir" ]]; then
  sed -n '2,12p' "$0" | sed 's/^# \{0,1\}//'
  exit 2
fi

mkdir -p "$dir"
dir="$(cd "$dir" && pwd)"
if git -C "$dir" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
  echo "HATA: $dir bir git deposunun içinde. Gizli dosyalar için depo dışında bir klasör kullanın (ör. ~/survey-imza)." >&2
  exit 1
fi

prepare_secrets() {
  tmp="$(mktemp -d)"
  trap 'rm -rf "$tmp"' EXIT

  p12="$dir/dagitim.p12"
  shopt -s nullglob
  cers=("$dir"/*.cer)
  profiles=("$dir"/*.mobileprovision)
  keys=("$dir"/AuthKey_*.p8)
  shopt -u nullglob

  if [[ ${#cers[@]} -eq 1 && -f "$dir/dagitim.key" ]]; then
    openssl x509 -inform DER -in "${cers[0]}" -out "$tmp/cert.pem" 2>/dev/null || cp "${cers[0]}" "$tmp/cert.pem"
    subject="$(openssl x509 -in "$tmp/cert.pem" -noout -subject)"
    [[ "$subject" == *"Apple Distribution"* || "$subject" == *"iPhone Distribution"* ]] \
      || { echo "HATA: Bu sertifika Apple Distribution değil: $subject" >&2; exit 1; }
    if [[ "$(openssl x509 -in "$tmp/cert.pem" -noout -pubkey)" != "$(openssl pkey -in "$dir/dagitim.key" -pubout)" ]]; then
      echo "HATA: dagitim.key bu sertifikaya ait değil." >&2
      exit 1
    fi
    chain=()
    if curl -fsSL --max-time 20 -o "$tmp/wwdr.cer" https://www.apple.com/certificateauthority/AppleWWDRCAG3.cer \
       && openssl x509 -inform DER -in "$tmp/wwdr.cer" -out "$tmp/wwdr.pem" 2>/dev/null; then
      chain=(-certfile "$tmp/wwdr.pem")
    fi
    P12_PASSWORD="$(openssl rand -base64 24)"
    openssl pkcs12 -export -inkey "$dir/dagitim.key" -in "$tmp/cert.pem" "${chain[@]}" -name "Apple Distribution" \
      -keypbe PBE-SHA1-3DES -certpbe PBE-SHA1-3DES -macalg sha1 -passout "pass:$P12_PASSWORD" -out "$p12"
    chmod 600 "$p12"
    echo "macOS uyumlu .p12 üretildi: $p12"
  elif [[ -f "$p12" ]]; then
    if [[ -z "${P12_PASSWORD:-}" ]]; then
      read -r -s -p ".p12 parolası: " P12_PASSWORD
      echo
    fi
    openssl pkcs12 -in "$p12" -passin "pass:$P12_PASSWORD" -nokeys -noout 2>/dev/null \
      || openssl pkcs12 -legacy -in "$p12" -passin "pass:$P12_PASSWORD" -nokeys -noout 2>/dev/null \
      || { echo "HATA: .p12 açılamadı (parola yanlış veya bozuk)." >&2; exit 1; }
  else
    echo "HATA: Klasörde (*.cer + dagitim.key) veya dagitim.p12 bulunamadı." >&2
    exit 1
  fi

  [[ ${#profiles[@]} -eq 1 ]] || { echo "HATA: Klasörde tek bir .mobileprovision olmalı (bulunan: ${#profiles[@]})." >&2; exit 1; }
  profile_xml="$(openssl smime -inform DER -verify -noverify -in "${profiles[0]}" 2>/dev/null || true)"
  if [[ "$profile_xml" == *"<key>ProvisionedDevices</key>"* ]]; then
    echo "HATA: Profil cihaz listeli (Development/Ad Hoc). App Store Connect türünde profil gerekir." >&2
    exit 1
  fi
  if [[ "$profile_xml" != *"$BUNDLE_ID"* ]]; then
    echo "HATA: Profil $BUNDLE_ID uygulamasına ait görünmüyor." >&2
    exit 1
  fi

  [[ ${#keys[@]} -eq 1 ]] || { echo "HATA: Klasörde tek bir AuthKey_XXXXXXXXXX.p8 olmalı (bulunan: ${#keys[@]})." >&2; exit 1; }
  key_id="$(basename "${keys[0]}" .p8)"
  key_id="${key_id#AuthKey_}"

  if [[ -z "${ASC_ISSUER_ID:-}" ]]; then
    read -r -p "App Store Connect Issuer ID: " ASC_ISSUER_ID
  fi
  ASC_ISSUER_ID="$(printf '%s' "$ASC_ISSUER_ID" | tr -d '[:space:]')"
  [[ -n "$ASC_ISSUER_ID" ]] || { echo "HATA: Issuer ID boş olamaz." >&2; exit 1; }

  VAL_BUILD_CERTIFICATE_BASE64="$(base64 -w0 "$p12")"
  VAL_P12_PASSWORD="$P12_PASSWORD"
  VAL_BUILD_PROVISION_PROFILE_BASE64="$(base64 -w0 "${profiles[0]}")"
  VAL_KEYCHAIN_PASSWORD="$(openssl rand -base64 24)"
  VAL_ASC_KEY_ID="$key_id"
  VAL_ASC_ISSUER_ID="$ASC_ISSUER_ID"
  VAL_ASC_KEY_BASE64="$(base64 -w0 "${keys[0]}")"
}

case "$mode" in
  hazirla)
    prepare_secrets
    out="$dir/github-secrets.txt"
    (
      umask 077
      cat > "$out" <<EOF
BUILD_CERTIFICATE_BASE64
$VAL_BUILD_CERTIFICATE_BASE64

P12_PASSWORD
$VAL_P12_PASSWORD

BUILD_PROVISION_PROFILE_BASE64
$VAL_BUILD_PROVISION_PROFILE_BASE64

KEYCHAIN_PASSWORD
$VAL_KEYCHAIN_PASSWORD

APP_STORE_CONNECT_API_KEY_ID
$VAL_ASC_KEY_ID

APP_STORE_CONNECT_API_ISSUER_ID
$VAL_ASC_ISSUER_ID

APP_STORE_CONNECT_API_KEY_BASE64
$VAL_ASC_KEY_BASE64
EOF
    )
    echo "Hazırlandı (0600): $out"
    ;;

  yukle)
    command -v gh >/dev/null || { echo "HATA: gh CLI kurulu değil." >&2; exit 1; }
    gh auth status >/dev/null 2>&1 || { echo "HATA: gh oturumu açık değil (gh auth login)." >&2; exit 1; }
    prepare_secrets

    set_secret() {
      printf '%s' "$2" | gh secret set "$1" -R "$REPO" --env "$ENVIRONMENT" >/dev/null
      echo "  ✓ $1 ($ENVIRONMENT)"
    }
    echo "GitHub Environment secrets yükleniyor ($REPO · $ENVIRONMENT):"
    set_secret BUILD_CERTIFICATE_BASE64 "$VAL_BUILD_CERTIFICATE_BASE64"
    set_secret P12_PASSWORD "$VAL_P12_PASSWORD"
    set_secret BUILD_PROVISION_PROFILE_BASE64 "$VAL_BUILD_PROVISION_PROFILE_BASE64"
    set_secret KEYCHAIN_PASSWORD "$VAL_KEYCHAIN_PASSWORD"
    set_secret APP_STORE_CONNECT_API_KEY_ID "$VAL_ASC_KEY_ID"
    set_secret APP_STORE_CONNECT_API_ISSUER_ID "$VAL_ASC_ISSUER_ID"
    set_secret APP_STORE_CONNECT_API_KEY_BASE64 "$VAL_ASC_KEY_BASE64"
    echo
    echo "Tamam! Yüklemek için: gh workflow run ios-release.yml -f upload_testflight=true"
    ;;

  *)
    echo "Bilinmeyen komut: $mode (hazirla veya yukle)" >&2
    exit 2
    ;;
esac
