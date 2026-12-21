// Run from the repository root with Playwright and Chromium installed.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const { chromium } = require('playwright');

(async () => {
  const browser = await chromium.launch({ executablePath: process.env.CHROME_BIN || undefined });
  try {
    const page = await browser.newPage();
    const errors = [];
    page.on('pageerror', e => errors.push(e.message));
    page.setDefaultTimeout(5000);
    await page.route('**/*', route => {
      const url = new URL(route.request().url());
      if (url.hostname !== 'localhost') return route.abort();
      const path = '.' + url.pathname.replace(/\/$/, '/index.html');
      return fs.existsSync(path) ? route.fulfill({ path }) : route.abort();
    });
    const click = selector => page.locator(selector).evaluate(e => e.click());
    const value = selector => page.locator(selector).inputValue();
    const update = (selector, v) => page.locator(selector).evaluate((e, v) => {
      e.value = v;
      e.dispatchEvent(new Event('change', { bubbles: true }));
    }, v);
    async function download(selector) {
      const pending = page.waitForEvent('download');
      await click(selector);
      return fs.readFileSync(await (await pending).path());
    }
    await page.goto('http://localhost/tr/');
    assert.equal(await value('#num-front-overlap'), '80');
    assert.equal(await value('#num-side-overlap'), '70');
    await update('#num-spacing', '23');
    await click('#project-undo');
    assert.equal(await value('#num-spacing'), '18');
    await page.keyboard.press('Control+y');
    assert.equal(await value('#num-spacing'), '23');
    await page.waitForFunction(() => document.querySelector('#project-recent').options.length > 0);
    const file = await download('#project-download');
    await page.reload();
    await page.waitForFunction(() => !document.querySelector('#project-restore').disabled);
    await click('#project-restore');
    assert.equal(await value('#num-spacing'), '23');
    await click('[data-preset=barrier]');
    await page.setInputFiles('#project-file', { name: 'field.json', mimeType: 'application/json', buffer: file });
    await page.waitForFunction(() => document.querySelector('#num-spacing').value === '23');
    assert.deepEqual(JSON.parse(await download('#project-download')), JSON.parse(file));
    await page.goto('http://localhost/?panel=battery');
    await update('#num-battery-min', '2');
    assert.equal(await page.getAttribute('#btn-export-plan', 'aria-disabled'), 'true');
    await update('#num-battery-min', '4');
    assert.ok((await download('#btn-export-plan')).includes('battery-2.plan'));
    await page.goto('http://localhost/tr/?preset=field');
    await update('#num-altitude', '10');
    await page.locator('#coverage-panel > summary').click();
    await page.locator('#coverage-show').check();
    await page.locator('#coverage-frames').check();
    await page.waitForSelector('.coverage-raster');
    assert.ok(await page.locator('.photo-frame').count() > 1);
    const gaps = () => page.locator('#coverage-stats').evaluate(e => parseFloat(e.textContent.split('·')[1]));
    const before = await gaps();
    assert.ok(before > 0);
    await click('#coverage-improve');
    assert.ok((await gaps()) < before);
    assert.equal(await page.getAttribute('#mission-checks', 'data-level'), 'ok');
    await page.goto('http://localhost/tr/');
    await click('#btn-clear-all');
    await page.locator('#areas-panel > summary').click();
    await page.locator('#corridor-draw').click();
    for (const [x,y] of [[120,300],[375,300],[375,510]]) await page.mouse.click(x,y);
    await click('#btn-draw-finish');
    const strip = JSON.parse(await download('#project-download'));
    assert.ok(strip.options.clipToBoundary && strip.surveyPolygon.length >= 4);
    await page.locator('#area-add').click();
    for (const [x,y] of [[600,300],[730,300],[730,430],[600,430]]) await page.mouse.click(x,y);
    await click('#btn-draw-finish');
    assert.equal(JSON.parse(await download('#project-download')).options.additionalPolygons.length, 1);
    const geo = JSON.parse(await download('#btn-export-geojson'));
    assert.equal(geo.features.filter(f => f.properties.role === 'surveyArea').length, 2);
    const kml = await download('#btn-export-kml');
    await page.setInputFiles('#kml-import', { name: 'areas.kml', mimeType: 'application/vnd.google-earth.kml+xml', buffer: kml });
    await page.waitForFunction(() => document.querySelector('#input-mission-name').value === 'areas');
    const imported = JSON.parse(await download('#project-download'));
    assert.equal(imported.options.additionalPolygons.length, 1);
    assert.equal(imported.obstacles.length, 0);
    assert.equal(imported.homePosition, null);
    await update('#turn-power', 180);
    await update('#cruise-power', 120);
    await page.locator('#compare-panel > summary').click();
    await page.locator('#compare-run').click();
    await page.waitForSelector('#compare-results button:nth-child(6)', { state: 'attached', timeout: 20000 });
    assert.ok((await page.textContent('#compare-results')).includes('Wh'));
    await page.locator('#compare-results button:nth-child(3)').click();
    await click('#area-remove');
    assert.equal(JSON.parse(await download('#project-download')).options.additionalPolygons.length, 0);
    await page.setViewportSize({ width: 390, height: 844 });
    await page.goto('http://localhost/tr/?preset=field');
    assert.ok(await page.locator('.wp-badge').count() < 30);
    await page.locator('#btn-toggle-sidebar').click();
    await page.locator('#areas-panel > summary').click();
    await page.locator('#area-add').click();
    assert.equal(await page.locator('#draw-banner').isVisible(), true);
    // GitHub Pages runs the same examples without HTTP calls to a Worker.
    await page.goto('http://localhost/api-docs/?lang=tr');
    await page.waitForSelector('#map polyline');
    assert.equal(await page.locator('#stats').innerText(), '1036 m · 10 hat · 24 nokta');
    const localPlan = await page.evaluate(async () => {
      const schema = await (await SurveyPlanner.request('/openapi.json')).json();
      const input = schema.paths['/v1/plan'].post.requestBody.content['application/json'].example;
      const data = await SurveyPlanner.plan(input);
      return data.route.features.find(f => f.properties.role === 'flightPath').geometry.type;
    });
    assert.equal(localPlan, 'LineString');
    await page.setInputFiles('#file', { name: 'areas.kml', mimeType: 'application/vnd.google-earth.kml+xml', buffer: kml });
    await page.selectOption('#format', 'kmz');
    await click('#run');
    await page.waitForSelector('#save:visible');
    assert.ok((await download('#save')).includes('wpmz/waylines.wpml'));
    assert.deepEqual(errors, []);
    console.log('Browser checks passed');
  } finally {
    await browser.close();
  }
})().catch(err => { console.error(err); process.exitCode = 1; });
