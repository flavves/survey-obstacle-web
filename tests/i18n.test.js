const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');

const ROOT = path.resolve(__dirname, '..');
const LOCALES_DIR = path.join(ROOT, 'locales');
const planner = require('../planner.js');
const bundle = require('../locales/bundle.js');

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

function placeholders(str) {
  return Array.from(String(str).matchAll(/\{([a-zA-Z0-9_]+)\}/g), (m) => m[1]).sort();
}

test('all 6 locale JSON files match locales/en.json keys and placeholders', () => {
  const languages = JSON.parse(fs.readFileSync(path.join(LOCALES_DIR, 'languages.json'), 'utf8'));
  const codes = languages.map((l) => l.code);
  for (const required of ['en', 'tr', 'es', 'fr', 'az', 'de']) {
    assert.ok(codes.includes(required), `Missing required language ${required} in locales/languages.json`);
  }

  const enFlat = flattenKeys(JSON.parse(fs.readFileSync(path.join(LOCALES_DIR, 'en.json'), 'utf8')));

  for (const code of codes) {
    const data = JSON.parse(fs.readFileSync(path.join(LOCALES_DIR, `${code}.json`), 'utf8'));
    const flat = flattenKeys(data);
    for (const [key, enVal] of Object.entries(enFlat)) {
      assert.ok(key in flat, `[${code}] Missing translation key: ${key}`);
      assert.equal(typeof flat[key], 'string', `[${code}] Non-string key: ${key}`);
      assert.ok(flat[key].trim().length > 0, `[${code}] Empty key: ${key}`);
      assert.deepEqual(
        placeholders(flat[key]),
        placeholders(enVal),
        `[${code}] Placeholder mismatch on key: ${key}`
      );
    }
    for (const key of Object.keys(flat)) {
      assert.ok(key in enFlat, `[${code}] Unknown extra key: ${key}`);
    }
  }
});

test('all data-i18n attributes in index.html exist in locales/en.json and bundle.js is in sync', () => {
  const html = fs.readFileSync(path.join(ROOT, 'index.html'), 'utf8');
  const enUi = JSON.parse(fs.readFileSync(path.join(LOCALES_DIR, 'en.json'), 'utf8')).ui;
  const htmlKeys = new Set([...html.matchAll(/data-i18n(?:-(?:title|aria|alt))?="([^"]+)"/g)].map((m) => m[1]));

  for (const key of htmlKeys) {
    assert.ok(typeof enUi[key] === 'string' && enUi[key].length > 0, `Missing HTML data-i18n key in en.json: ${key}`);
  }

  // Verify bundle.js matches locales/*.json
  const languages = JSON.parse(fs.readFileSync(path.join(LOCALES_DIR, 'languages.json'), 'utf8'));
  assert.deepEqual(bundle.languages, languages);
  for (const lang of languages) {
    const raw = JSON.parse(fs.readFileSync(path.join(LOCALES_DIR, `${lang.code}.json`), 'utf8'));
    assert.deepEqual(bundle.locales[lang.code], raw, `locales/bundle.js out of sync for ${lang.code}`);
  }

  // Verify python/survey_obstacle_planner/locales.json matches locales/*.json
  const pyLocales = JSON.parse(
    fs.readFileSync(path.join(ROOT, 'python', 'survey_obstacle_planner', 'locales.json'), 'utf8')
  );
  assert.deepEqual(pyLocales.languages, languages.map((l) => l.code));
  for (const lang of languages) {
    const raw = JSON.parse(fs.readFileSync(path.join(LOCALES_DIR, `${lang.code}.json`), 'utf8'));
    assert.deepEqual(pyLocales.planner[lang.code], raw.planner, `Python locales.json out of sync for ${lang.code}`);
  }
});

test('planner.js emits localized errors and KML labels for all 6 languages', () => {
  const origin = { lat: 47.397742, lon: 8.545594 };
  const p1 = planner.geoAtDistanceAndAzimuth(origin, 100, 90);
  const p2 = planner.geoAtDistanceAndAzimuth(p1, 100, 180);
  const p3 = planner.geoAtDistanceAndAzimuth(p2, 100, 270);
  const polygon = [origin, p1, p2, p3];

  const expectedPhrases = {
    en: { err: 'No safe path', kml: 'Full Flight Path' },
    tr: { err: 'güvenli bir rota', kml: 'Tam Uçuş Rotası' },
    es: { err: 'ruta segura', kml: 'Ruta de vuelo completa' },
    fr: { err: 'chemin sûr', kml: 'Trajectoire de vol complète' },
    az: { err: 'təhlükəsiz yol', kml: 'Tam Uçuş Marşrutu' },
    de: { err: 'sicherer Pfad', kml: 'Gesamte Flugroute' },
  };

  const proj = planner.makeLocalProjection(origin);
  const blocker = {
    type: 'polygon',
    vertices: [
      [-10, -60],
      [110, -60],
      [110, -40],
      [-10, -40],
    ].map(([x, y]) => proj.toGeo({ x, y })),
  };

  for (const [lang, exp] of Object.entries(expectedPhrases)) {
    const blocked = planner.planSurvey({ surveyPolygon: polygon, obstacles: [blocker], options: { lang, spacing: 20 } });
    assert.equal(blocked.ok, false);
    assert.ok(blocked.error.includes(exp.err), `[${lang}] Expected '${exp.err}' in '${blocked.error}'`);

    const okRes = planner.planSurvey({ surveyPolygon: polygon, obstacles: [], options: { lang, spacing: 25 } });
    const kml = planner.exportToKML({ surveyPolygon: polygon, obstacles: [], options: { lang, altitude: 30 }, result: okRes });
    assert.ok(kml.includes(exp.kml), `[${lang}] Expected '${exp.kml}' in KML export`);
  }
});
