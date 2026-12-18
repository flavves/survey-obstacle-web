#!/usr/bin/env node
/**
 * Validate all locales/*.json against locales/en.json and synchronize:
 *   1. locales/bundle.js                          (full multi-locale preload for Node/npm/offline)
 *   2. locales/lang-<code>.js                     (compact single-language browser preloads)
 *   3. python/survey_obstacle_planner/locales.json (compact planner + KML locales for PyPI)
 */
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const LOCALES_DIR = path.join(ROOT, 'locales');
const LANGUAGES_PATH = path.join(LOCALES_DIR, 'languages.json');
const BUNDLE_PATH = path.join(LOCALES_DIR, 'bundle.js');
const PY_LOCALES_PATH = path.join(ROOT, 'python', 'survey_obstacle_planner', 'locales.json');

function flattenKeys(obj, prefix = '') {
  const out = {};
  for (const [k, v] of Object.entries(obj)) {
    const key = prefix ? `${prefix}.${k}` : k;
    if (v && typeof v === 'object' && !Array.isArray(v)) {
      Object.assign(out, flattenKeys(v, key));
    } else {
      out[key] = v;
    }
  }
  return out;
}

function extractPlaceholders(str) {
  if (typeof str !== 'string') return [];
  return Array.from(str.matchAll(/\{([a-zA-Z0-9_]+)\}/g), (m) => m[1]).sort();
}

const languages = JSON.parse(fs.readFileSync(LANGUAGES_PATH, 'utf8'));
const enRaw = JSON.parse(fs.readFileSync(path.join(LOCALES_DIR, 'en.json'), 'utf8'));
const enFlat = flattenKeys(enRaw);

const allLocales = {};
const pyLocales = {
  languages: languages.map((l) => l.code),
  planner: {},
};

const errors = [];

for (const lang of languages) {
  const filePath = path.join(LOCALES_DIR, `${lang.code}.json`);
  if (!fs.existsSync(filePath)) {
    errors.push(`Missing locale file: locales/${lang.code}.json`);
    continue;
  }
  const data = JSON.parse(fs.readFileSync(filePath, 'utf8'));
  const flat = flattenKeys(data);

  for (const [k, enVal] of Object.entries(enFlat)) {
    if (!(k in flat)) {
      errors.push(`[${lang.code}] Missing key: ${k}`);
      continue;
    }
    if (typeof flat[k] !== 'string' || flat[k].trim() === '') {
      errors.push(`[${lang.code}] Empty or non-string value for key: ${k}`);
      continue;
    }
    const expectedPh = extractPlaceholders(enVal).join(',');
    const actualPh = extractPlaceholders(flat[k]).join(',');
    if (expectedPh !== actualPh) {
      errors.push(`[${lang.code}] Placeholder mismatch on ${k}: expected {${expectedPh}}, got {${actualPh}}`);
    }
  }

  for (const k of Object.keys(flat)) {
    if (!(k in enFlat)) {
      errors.push(`[${lang.code}] Extra unknown key: ${k}`);
    }
  }

  allLocales[lang.code] = data;
  pyLocales.planner[lang.code] = data.planner;
}

if (errors.length > 0) {
  console.error('Locale validation failed:\n' + errors.map((e) => `  - ${e}`).join('\n'));
  process.exit(1);
}

const bundleSource = `/* Auto-generated from locales/*.json by scripts/sync-locales.mjs — do not edit directly. */
(function (root, factory) {
  const api = factory();
  if (typeof module === 'object' && module.exports) {
    module.exports = api;
  }
  if (root) {
    root.SurveyLocales = api;
  }
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';
  return ${JSON.stringify({ languages, locales: allLocales }, null, 2)};
});
`;

fs.writeFileSync(BUNDLE_PATH, bundleSource, 'utf8');
fs.writeFileSync(PY_LOCALES_PATH, JSON.stringify(pyLocales, null, 2) + '\n', 'utf8');

for (const lang of languages) {
  const singlePayload = {
    languages,
    locales: { [lang.code]: allLocales[lang.code] },
  };
  const singleSource = `/* Auto-generated single-locale preload (${lang.code}) by scripts/sync-locales.mjs — do not edit directly. */
(function (root) {
  'use strict';
  var payload = ${JSON.stringify(singlePayload)};
  if (!root.SurveyLocales) {
    root.SurveyLocales = payload;
  } else {
    root.SurveyLocales.languages = payload.languages;
    root.SurveyLocales.locales = Object.assign(root.SurveyLocales.locales || {}, payload.locales);
  }
})(typeof globalThis !== 'undefined' ? globalThis : this);
`;
  fs.writeFileSync(path.join(LOCALES_DIR, `lang-${lang.code}.js`), singleSource, 'utf8');
}

console.log(
  `Synced ${languages.length} locales (${languages.map((l) => l.code).join(', ')}), ${Object.keys(enFlat).length} keys each (+ per-language preloads).`
);
