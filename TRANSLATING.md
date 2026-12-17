# Translating Survey Obstacle Planner

Thank you for helping make **Survey Obstacle Planner** accessible in more languages!

All translations for both the **Web App** and the **Python Library / CLI** live in standard JSON files under [`locales/`](locales/) with `{placeholder}` variables, fully compatible with **Crowdin** and **Hosted Weblate**.

## Currently Supported Languages

| Code | Language | File |
| --- | --- | --- |
| `en` | English (Source) | [`locales/en.json`](locales/en.json) |
| `tr` | Türkçe | [`locales/tr.json`](locales/tr.json) |
| `es` | Español | [`locales/es.json`](locales/es.json) |
| `fr` | Français | [`locales/fr.json`](locales/fr.json) |
| `az` | Azərbaycanca | [`locales/az.json`](locales/az.json) |
| `de` | Deutsch | [`locales/de.json`](locales/de.json) |

## Option 1 — Translate in Your Browser on Crowdin (Recommended)

Translate directly in your browser without touching Git or JSON files:

- **Crowdin Project:** [crowdin.com/project/survey-obstacle-planner](https://crowdin.com/project/survey-obstacle-planner)

This repository automatically synchronizes with Crowdin via [`crowdin.yml`](crowdin.yml) and [`.github/workflows/crowdin.yml`](.github/workflows/crowdin.yml) (mapping `locales/en.json` → `locales/%two_letters_code%.json`, regenerating browser & Python bundles with `npm run sync-locales`, and verifying all `{placeholder}` tokens in CI).

*(Hosted Weblate configuration is also included in [`.weblate`](.weblate) for forks or mirrors.)*

## Option 2 — Add or Improve a Language via GitHub Pull Request

1. Copy [`locales/en.json`](locales/en.json) to `locales/<code>.json` (using an ISO 639-1 two-letter code, e.g. `locales/pt.json`, `locales/it.json`, `locales/ru.json`, `locales/ar.json`).
2. Translate the string values — **do not rename keys** and **preserve `{placeholder}` tokens** such as `{n}`, `{angle}`, `{dist}`, `{saved}`, `{name}`, `{r}`, `{file}`.
3. Register the language in [`locales/languages.json`](locales/languages.json):
   ```json
   {
     "code": "pt",
     "short": "PT",
     "name": "Portuguese",
     "nativeName": "Português",
     "bcp47": "pt-BR"
   }
   ```
4. Sync the browser & Python locale bundles and run tests:
   ```bash
   npm run sync-locales
   npm test
   ```
5. Open a Pull Request on GitHub following [CONTRIBUTING.md](CONTRIBUTING.md) (or open a [Translation Request issue](https://github.com/flavves/survey-obstacle-web/issues/new?template=translation_request.yml) to request a new language).

## Guidelines for Translators

- Keep button and toolbar labels short so they fit cleanly on narrow screens.
- Preserve exact `{placeholder}` tokens (CI automatically verifies placeholder parity against `locales/en.json`).
- Keep aviation/GCS acronyms clear (`KML`, `GeoJSON`, `QGC .plan`, `RTL`, `WP`, `2-Opt`).
