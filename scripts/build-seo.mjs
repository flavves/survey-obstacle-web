#!/usr/bin/env node
/**
 * Generate static localized app entry pages (/tr/, /es/, /fr/, /az/, /de/)
 * from index.html + locales/*.json and rebuild sitemap.xml with full hreflang annotations.
 */
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..');
const BASE_URL = 'https://planner.batuhanokmen.com';
const LANGUAGES = JSON.parse(fs.readFileSync(path.join(ROOT, 'locales', 'languages.json'), 'utf8'));
const TEMPLATE_HTML = fs.readFileSync(path.join(ROOT, 'index.html'), 'utf8');

function escapeHtml(str) {
  return String(str)
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;');
}

function escapeAttr(str) {
  return escapeHtml(str).replace(/"/g, '&quot;');
}

function replaceAttrInTag(tagStr, attrName, newValue) {
  const escaped = escapeAttr(newValue);
  const re = new RegExp(`(\\s${attrName}=")[^"]*(")`, 'i');
  if (re.test(tagStr)) {
    return tagStr.replace(re, `$1${escaped}$2`);
  }
  return tagStr.replace(/>$/, ` ${attrName}="${escaped}">`);
}

function localizeHtml(template, langMeta, localeData) {
  const { code, bcp47 } = langMeta;
  const ui = localeData.ui;
  const pageUrl = `${BASE_URL}/${code}/`;
  const ogLocale = bcp47.replace('-', '_');
  const altLocales = LANGUAGES.filter((l) => l.code !== code).map((l) => l.bcp47.replace('-', '_'));

  let html = template;

  // 1. Root <html> attributes (page language + relative asset base for subfolder)
  html = html.replace(
    /<html\s+lang="en"\s+data-page-lang="en">/,
    `<html lang="${code}" data-page-lang="${code}" data-asset-base="../">`
  );

  // 2. Title & Meta Description
  html = html.replace(/<title>[\s\S]*?<\/title>/, `<title>${escapeHtml(ui.pageTitle)}</title>`);
  html = html.replace(
    /<meta\s+name="description"\s+content="[^"]*">/,
    `<meta name="description" content="${escapeAttr(ui.pageDescription)}">`
  );

  // 3. Self-referencing canonical URL
  html = html.replace(
    /<link\s+rel="canonical"\s+href="[^"]*">/,
    `<link rel="canonical" href="${pageUrl}">`
  );

  // 4. Open Graph & Twitter Card metadata
  html = html.replace(
    /<meta\s+property="og:url"\s+content="[^"]*">/,
    `<meta property="og:url" content="${pageUrl}">`
  );
  html = html.replace(
    /<meta\s+property="og:title"\s+content="[^"]*">/,
    `<meta property="og:title" content="${escapeAttr(ui.pageTitle)}">`
  );
  html = html.replace(
    /<meta\s+property="og:description"\s+content="[^"]*">/,
    `<meta property="og:description" content="${escapeAttr(ui.pageDescription)}">`
  );
  html = html.replace(
    /<meta\s+property="og:locale"\s+content="[^"]*">(?:\s*<meta\s+property="og:locale:alternate"\s+content="[^"]*">)*/,
    [
      `<meta property="og:locale" content="${ogLocale}">`,
      ...altLocales.map((alt) => `  <meta property="og:locale:alternate" content="${alt}">`),
    ].join('\n')
  );
  html = html.replace(
    /<meta\s+name="twitter:title"\s+content="[^"]*">/,
    `<meta name="twitter:title" content="${escapeAttr(ui.pageTitle)}">`
  );
  html = html.replace(
    /<meta\s+name="twitter:description"\s+content="[^"]*">/,
    `<meta name="twitter:description" content="${escapeAttr(ui.pageDescription)}">`
  );

  // 5. Update JSON-LD WebApplication url, name, description, and inLanguage
  html = html.replace(
    /<script type="application\/ld\+json">([\s\S]*?)<\/script>/,
    (_, jsonRaw) => {
      const parsed = JSON.parse(jsonRaw);
      if (Array.isArray(parsed['@graph'])) {
        for (const node of parsed['@graph']) {
          if (node['@type'] === 'WebApplication') {
            node['@id'] = `${pageUrl}#webapp`;
            node.name = ui.appTitle;
            node.url = pageUrl;
            node.description = ui.pageDescription;
            node.inLanguage = code;
          }
        }
      }
      const formatted = JSON.stringify(parsed, null, 2)
        .split('\n')
        .map((line) => `    ${line}`)
        .join('\n');
      return `<script type="application/ld+json">\n${formatted}\n  </script>`;
    }
  );

  // 6. Rewrite relative asset & guide links for /<code>/ subfolder
  const assetRewrites = [
    ['href="favicon.svg"', 'href="../favicon.svg"'],
    ['href="site.webmanifest"', 'href="../site.webmanifest"'],
    ['href="vendor/leaflet.css"', 'href="../vendor/leaflet.css"'],
    ['href="styles.css"', 'href="../styles.css"'],
    ['src="vendor/leaflet.js"', 'src="../vendor/leaflet.js"'],
    ['src="vendor/clipper.js"', 'src="../vendor/clipper.js"'],
    ['src="locales/lang-en.js"', `src="../locales/lang-${code}.js"`],
    ['src="planner.js"', 'src="../planner.js"'],
    ['src="projects.js"', 'src="../projects.js"'],
    ['src="app.js"', 'src="../app.js"'],
    ['src="assets/demos/', 'src="../assets/demos/'],
    ['srcset="assets/demos/', 'srcset="../assets/demos/'],
    ['poster="assets/demos/', 'poster="../assets/demos/'],
    ['href="guide/"', code === 'tr' ? 'href="rehber/"' : 'href="../guide/"'],
    ['href="dji-pilot-2-kmz/"', 'href="../dji-pilot-2-kmz/"'],
    ['href="qgroundcontrol-obstacle-avoidance/"', 'href="../qgroundcontrol-obstacle-avoidance/"'],
    ['href="drone-gsd-calculator/"', 'href="../drone-gsd-calculator/"'],
    ['href="mission-converter/"', 'href="../mission-converter/"'],
    ['href="api-docs/"', code === 'tr' ? 'href="../api-docs/?lang=tr"' : 'href="../api-docs/"'],
    ['href="sdks/"', 'href="../sdks/"'],
  ];
  for (const [from, to] of assetRewrites) {
    html = html.split(from).join(to);
  }

  // 7. Pre-render all data-i18n-* attributes directly into static HTML for bots & zero-FOUC paint
  const attrMap = [
    ['data-i18n-title', 'title'],
    ['data-i18n-aria', 'aria-label'],
    ['data-i18n-alt', 'alt'],
    ['data-i18n-placeholder', 'placeholder'],
  ];
  html = html.replace(/<[a-z0-9]+(?:\s[^>]*)?>/gi, (tag) => {
    let updated = tag;
    for (const [dataAttr, targetAttr] of attrMap) {
      const m = updated.match(new RegExp(`${dataAttr}="([^"]+)"`));
      if (m && typeof ui[m[1]] === 'string') {
        updated = replaceAttrInTag(updated, targetAttr, ui[m[1]]);
      }
    }
    return updated;
  });

  // 8. Pre-render all data-i18n inner text nodes
  html = html.replace(
    /<([a-z0-9]+)([^>]*\sdata-i18n="([^"]+)"[^>]*)>([^<]*)<\/\1>/gi,
    (full, tag, attrs, key) => {
      if (typeof ui[key] !== 'string') return full;
      return `<${tag}${attrs}>${escapeHtml(ui[key])}</${tag}>`;
    }
  );

  // 9. Mark matching language <option> as selected & localize default mission filename
  html = html.replace(
    new RegExp(`<option value="${code}">`),
    `<option value="${code}" selected>`
  );
  if (typeof ui.defaultMissionName === 'string') {
    html = html.replace(
      /(<input[^>]*id="input-mission-name"[^>]*value=")[^"]*(")/,
      `$1${escapeAttr(ui.defaultMissionName)}$2`
    );
  }

  // 10. Localize <noscript> summary heading and paragraph
  const guideHref = code === 'tr' ? 'rehber/' : '../guide/';
  html = html.replace(
    /<noscript>[\s\S]*?<\/noscript>/,
    `<noscript>
    <section class="noscript-summary">
      <h2>${escapeHtml(ui.pageTitle)}</h2>
      <p>${escapeHtml(ui.pageDescription)}</p>
      <p>
        <a href="${guideHref}">${escapeHtml(ui.navGuideFaq)}</a> ·
        <a href="../dji-pilot-2-kmz/">DJI .kmz</a> ·
        <a href="../qgroundcontrol-obstacle-avoidance/">QGC</a> ·
        <a href="../drone-gsd-calculator/">GSD</a> ·
        <a href="../mission-converter/">${escapeHtml(ui.navConverter)}</a> ·
        <a href="../sdks/">${escapeHtml(ui.navSdks)}</a>
      </p>
    </section>
  </noscript>`
  );

  return html;
}

function buildSitemapXml(lastmod) {
  const appAlternates = [
    ...LANGUAGES.map((l) => ({
      hreflang: l.code,
      href: l.code === 'en' ? `${BASE_URL}/` : `${BASE_URL}/${l.code}/`,
    })),
    { hreflang: 'x-default', href: `${BASE_URL}/` },
  ];

  const guideAlternates = [
    { hreflang: 'en', href: `${BASE_URL}/guide/` },
    { hreflang: 'tr', href: `${BASE_URL}/tr/rehber/` },
    { hreflang: 'x-default', href: `${BASE_URL}/guide/` },
  ];

  const entries = [
    ...LANGUAGES.map((l) => ({
      loc: l.code === 'en' ? `${BASE_URL}/` : `${BASE_URL}/${l.code}/`,
      priority: l.code === 'en' ? '1.0' : '0.9',
      changefreq: 'weekly',
      alternates: appAlternates,
    })),
    {
      loc: `${BASE_URL}/guide/`,
      priority: '0.9',
      changefreq: 'weekly',
      alternates: guideAlternates,
    },
    {
      loc: `${BASE_URL}/tr/rehber/`,
      priority: '0.9',
      changefreq: 'weekly',
      alternates: guideAlternates,
    },
    {
      loc: `${BASE_URL}/dji-pilot-2-kmz/`,
      priority: '0.9',
      changefreq: 'weekly',
      alternates: [],
    },
    {
      loc: `${BASE_URL}/qgroundcontrol-obstacle-avoidance/`,
      priority: '0.9',
      changefreq: 'weekly',
      alternates: [],
    },
    {
      loc: `${BASE_URL}/drone-gsd-calculator/`,
      priority: '0.9',
      changefreq: 'weekly',
      alternates: [],
    },
    {
      loc: `${BASE_URL}/mission-converter/`,
      priority: '0.8',
      changefreq: 'weekly',
      alternates: [],
    },
    {
      loc: `${BASE_URL}/sdks/`,
      priority: '0.8',
      changefreq: 'weekly',
      alternates: [],
    },
    {
      loc: `${BASE_URL}/llms.txt`,
      priority: '0.4',
      changefreq: 'weekly',
      alternates: [],
    },
    {
      loc: `${BASE_URL}/llms-full.txt`,
      priority: '0.4',
      changefreq: 'weekly',
      alternates: [],
    },
  ];

  const lines = [
    '<?xml version="1.0" encoding="UTF-8"?>',
    '<urlset xmlns="http://www.sitemaps.org/schemas/sitemap/0.9"',
    '        xmlns:xhtml="http://www.w3.org/1999/xhtml">',
  ];

  for (const entry of entries) {
    lines.push('  <url>');
    lines.push(`    <loc>${entry.loc}</loc>`);
    for (const alt of entry.alternates) {
      lines.push(`    <xhtml:link rel="alternate" hreflang="${alt.hreflang}" href="${alt.href}" />`);
    }
    lines.push(`    <lastmod>${lastmod}</lastmod>`);
    lines.push(`    <changefreq>${entry.changefreq}</changefreq>`);
    lines.push(`    <priority>${entry.priority}</priority>`);
    lines.push('  </url>');
  }

  lines.push('</urlset>', '');
  return lines.join('\n');
}

function main() {
  const generated = [];

  for (const langMeta of LANGUAGES) {
    if (langMeta.code === 'en') continue;
    const localeData = JSON.parse(
      fs.readFileSync(path.join(ROOT, 'locales', `${langMeta.code}.json`), 'utf8')
    );
    const outDir = path.join(ROOT, langMeta.code);
    fs.mkdirSync(outDir, { recursive: true });
    const outPath = path.join(outDir, 'index.html');
    const localized = localizeHtml(TEMPLATE_HTML, langMeta, localeData);
    fs.writeFileSync(outPath, localized, 'utf8');
    generated.push(`${langMeta.code}/index.html`);
  }

  const today = new Date().toISOString().slice(0, 10);
  const sitemapXml = buildSitemapXml(today);
  fs.writeFileSync(path.join(ROOT, 'sitemap.xml'), sitemapXml, 'utf8');

  console.log(`Generated ${generated.length} localized pages (${generated.join(', ')}) and updated sitemap.xml.`);
}

main();
