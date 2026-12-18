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
    await click('#coverage-show');
    await click('#coverage-frames');
    await page.waitForSelector('.coverage-raster');
    assert.ok(await page.locator('.photo-frame').count() > 1);
    const gaps = () => page.locator('#coverage-stats').evaluate(e => parseFloat(e.textContent.split('·')[1]));
    const before = await gaps();
    assert.ok(before > 0);
    await click('#coverage-improve');
    assert.ok((await gaps()) < before);
    assert.equal(await page.getAttribute('#mission-checks', 'data-level'), 'ok');
    await page.setViewportSize({ width: 390, height: 844 });
    await page.goto('http://localhost/tr/?preset=field');
    assert.ok(await page.locator('.wp-badge').count() < 30);
    assert.deepEqual(errors, []);
    console.log('Browser checks passed');
  } finally {
    await browser.close();
  }
})().catch(err => { console.error(err); process.exitCode = 1; });
