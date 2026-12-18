import test from 'node:test';
import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import vm from 'node:vm';
import { fileURLToPath } from 'node:url';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const BASE_URL = 'https://planner.batuhanokmen.com';
const LANGUAGES = JSON.parse(fs.readFileSync(path.join(ROOT, 'locales', 'languages.json'), 'utf8'));

const ALL_PAGES = [
  { file: 'index.html', url: `${BASE_URL}/`, lang: 'en', isApp: true },
  { file: 'tr/index.html', url: `${BASE_URL}/tr/`, lang: 'tr', isApp: true },
  { file: 'es/index.html', url: `${BASE_URL}/es/`, lang: 'es', isApp: true },
  { file: 'fr/index.html', url: `${BASE_URL}/fr/`, lang: 'fr', isApp: true },
  { file: 'az/index.html', url: `${BASE_URL}/az/`, lang: 'az', isApp: true },
  { file: 'de/index.html', url: `${BASE_URL}/de/`, lang: 'de', isApp: true },
  { file: 'guide/index.html', url: `${BASE_URL}/guide/`, lang: 'en', isApp: false },
  { file: 'tr/rehber/index.html', url: `${BASE_URL}/tr/rehber/`, lang: 'tr', isApp: false },
  { file: 'dji-pilot-2-kmz/index.html', url: `${BASE_URL}/dji-pilot-2-kmz/`, lang: 'en', isApp: false },
  { file: 'qgroundcontrol-obstacle-avoidance/index.html', url: `${BASE_URL}/qgroundcontrol-obstacle-avoidance/`, lang: 'en', isApp: false },
  { file: 'drone-gsd-calculator/index.html', url: `${BASE_URL}/drone-gsd-calculator/`, lang: 'en', isApp: false },
  { file: 'mission-converter/index.html', url: `${BASE_URL}/mission-converter/`, lang: 'en', isApp: false },
  { file: 'sdks/index.html', url: `${BASE_URL}/sdks/`, lang: 'en', isApp: false },
];

function decodeEntities(str) {
  return str
    .replace(/&amp;/g, '&')
    .replace(/&lt;/g, '<')
    .replace(/&gt;/g, '>')
    .replace(/&quot;/g, '"');
}

function urlToDiskPath(url) {
  assert.ok(url.startsWith(`${BASE_URL}/`), `Unexpected URL origin: ${url}`);
  const rel = url.slice(BASE_URL.length + 1);
  if (!rel || rel.endsWith('/')) {
    return path.join(ROOT, rel, 'index.html');
  }
  return path.join(ROOT, rel);
}

test('every HTML page has valid DOCTYPE, metadata, canonical, single h1, single deferred analytics, and valid local links', () => {
  for (const page of ALL_PAGES) {
    const absPath = path.join(ROOT, page.file);
    assert.ok(fs.existsSync(absPath), `Missing page file: ${page.file}`);
    const html = fs.readFileSync(absPath, 'utf8');

    // 1. Must start cleanly with <!DOCTYPE html> (prevents Quirks Mode)
    assert.ok(
      html.startsWith('<!DOCTYPE html>'),
      `${page.file} must start with <!DOCTYPE html> on line 1`
    );

    // 2. Correct <html lang="...">
    const langMatch = html.match(/<html\s+[^>]*lang="([^"]+)"/i);
    assert.equal(langMatch && langMatch[1], page.lang, `${page.file} wrong html lang`);

    // 3. Title & Meta Description within SERP-friendly limits
    const titleMatch = html.match(/<title>([\s\S]*?)<\/title>/i);
    assert.ok(titleMatch, `${page.file} missing <title>`);
    const titleText = decodeEntities(titleMatch[1].trim());
    assert.ok(
      titleText.length >= 25 && titleText.length <= 72,
      `${page.file} title length ${titleText.length} out of bounds: ${titleText}`
    );

    const descMatch = html.match(/<meta\s+name="description"\s+content="([^"]*)"/i);
    assert.ok(descMatch, `${page.file} missing meta description`);
    const descText = decodeEntities(descMatch[1].trim());
    assert.ok(
      descText.length >= 90 && descText.length <= 170,
      `${page.file} description length ${descText.length} out of bounds: ${descText}`
    );

    // 4. Self-referencing canonical URL
    const canonicalMatch = html.match(/<link\s+rel="canonical"\s+href="([^"]+)"/i);
    assert.equal(canonicalMatch && canonicalMatch[1], page.url, `${page.file} wrong canonical URL`);

    // 5. Exactly one <h1>
    const h1Matches = [...html.matchAll(/<h1\b[^>]*>([\s\S]*?)<\/h1>/gi)];
    assert.equal(h1Matches.length, 1, `${page.file} must have exactly 1 <h1>, found ${h1Matches.length}`);

    // 6. Exactly one deferred GoatCounter tag
    const gcMatches = [...html.matchAll(/data-goatcounter="https:\/\/flavves\.goatcounter\.com\/count"/g)];
    assert.equal(gcMatches.length, 1, `${page.file} must have exactly 1 GoatCounter script, found ${gcMatches.length}`);
    assert.ok(
      /<script\s+data-goatcounter="[^"]+"\s+defer\b/.test(html),
      `${page.file} GoatCounter script should be deferred`
    );

    // 7. Parseable JSON-LD & visible FAQPage verification
    const jsonLdMatches = [...html.matchAll(/<script\s+type="application\/ld\+json">([\s\S]*?)<\/script>/gi)];
    assert.ok(jsonLdMatches.length >= 1, `${page.file} missing JSON-LD structured data`);

    const mainMatch = html.match(/<main\b[^>]*>([\s\S]*?)<\/main>/i);
    const visibleMainText = mainMatch ? decodeEntities(mainMatch[1].replace(/<[^>]+>/g, ' ').replace(/\s+/g, ' ')) : '';

    for (const m of jsonLdMatches) {
      const parsed = JSON.parse(m[1]);
      const graph = Array.isArray(parsed['@graph']) ? parsed['@graph'] : [parsed];
      for (const node of graph) {
        if (node['@type'] === 'FAQPage') {
          assert.ok(!page.isApp, `${page.file} app shell must not contain invisible FAQPage JSON-LD`);
          assert.ok(Array.isArray(node.mainEntity) && node.mainEntity.length >= 2, `${page.file} FAQPage needs questions`);
          for (const q of node.mainEntity) {
            assert.ok(
              visibleMainText.includes(q.name),
              `${page.file} FAQPage question not visibly rendered in <main>: "${q.name}"`
            );
          }
        }
      }
    }

    // 8. Verify all relative local href/src/srcset/poster links resolve to files on disk
    const pageDir = path.dirname(absPath);
    const localRefs = [
      ...html.matchAll(/\s(?:href|src|srcset|poster)="([^"]+)"/gi),
    ]
      .map((m) => m[1].trim().split(/\s+/)[0])
      .filter((ref) => !/^(?:https?:|mailto:|tel:|data:|#)/i.test(ref));

    for (const ref of localRefs) {
      const cleanRef = ref.split(/[?#]/)[0];
      if (!cleanRef) continue;
      let target = path.resolve(pageDir, cleanRef);
      if (cleanRef.endsWith('/') || (fs.existsSync(target) && fs.statSync(target).isDirectory())) {
        target = path.join(target, 'index.html');
      }
      assert.ok(fs.existsSync(target), `${page.file} has broken local reference "${ref}" -> ${target}`);
    }
  }
});

test('localized app pages have full hreflang reciprocity, pre-rendered titles, and matching single-locale preloads', () => {
  const expectedHrefs = {
    en: `${BASE_URL}/`,
    tr: `${BASE_URL}/tr/`,
    es: `${BASE_URL}/es/`,
    fr: `${BASE_URL}/fr/`,
    az: `${BASE_URL}/az/`,
    de: `${BASE_URL}/de/`,
    'x-default': `${BASE_URL}/`,
  };

  for (const lang of LANGUAGES) {
    const file = lang.code === 'en' ? 'index.html' : `${lang.code}/index.html`;
    const html = fs.readFileSync(path.join(ROOT, file), 'utf8');
    const localeData = JSON.parse(fs.readFileSync(path.join(ROOT, 'locales', `${lang.code}.json`), 'utf8'));

    // Check hreflang set
    const found = {};
    for (const m of html.matchAll(/<link\s+rel="alternate"\s+hreflang="([^"]+)"\s+href="([^"]+)"/gi)) {
      found[m[1]] = m[2];
    }
    assert.deepEqual(found, expectedHrefs, `${file} hreflang tags do not match expected set`);

    // Check pre-rendered H1 matches locale appTitle
    const h1 = decodeEntities(html.match(/<h1[^>]*>([\s\S]*?)<\/h1>/i)[1].trim());
    assert.equal(h1, localeData.ui.appTitle, `${file} pre-rendered <h1> mismatch`);

    // Check single-locale preload file exists & registers correct payload
    const preloadPath = path.join(ROOT, 'locales', `lang-${lang.code}.js`);
    assert.ok(fs.existsSync(preloadPath), `Missing single-locale preload: locales/lang-${lang.code}.js`);
    const sandbox = {};
    sandbox.globalThis = sandbox;
    vm.runInNewContext(fs.readFileSync(preloadPath, 'utf8'), sandbox);
    assert.deepEqual(JSON.parse(JSON.stringify(sandbox.SurveyLocales.locales[lang.code])), localeData);
    assert.deepEqual(JSON.parse(JSON.stringify(sandbox.SurveyLocales.languages)), LANGUAGES);
  }
});

test('sitemap.xml lists all public pages and valid hreflang targets', () => {
  const xml = fs.readFileSync(path.join(ROOT, 'sitemap.xml'), 'utf8');
  assert.ok(xml.includes('xmlns:xhtml="http://www.w3.org/1999/xhtml"'), 'sitemap.xml missing xhtml namespace');

  const locs = [...xml.matchAll(/<loc>([^<]+)<\/loc>/g)].map((m) => m[1]);
  assert.ok(locs.length >= ALL_PAGES.length + 2, 'sitemap.xml missing expected entries');

  for (const page of ALL_PAGES) {
    assert.ok(locs.includes(page.url), `sitemap.xml missing page URL: ${page.url}`);
  }

  for (const loc of locs) {
    const diskPath = urlToDiskPath(loc);
    assert.ok(fs.existsSync(diskPath), `sitemap.xml <loc> does not exist on disk: ${loc} -> ${diskPath}`);
  }

  for (const m of xml.matchAll(/<xhtml:link\s+rel="alternate"\s+hreflang="[^"]+"\s+href="([^"]+)"\s*\/>/g)) {
    const diskPath = urlToDiskPath(m[1]);
    assert.ok(fs.existsSync(diskPath), `sitemap.xml hreflang target missing on disk: ${m[1]}`);
  }
});
